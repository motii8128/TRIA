// 占有格子(OccupancyGridBuilder が作る GridData / nav_msgs::OccupancyGrid と同じ並び)から、
// MPPI が使う「膨張コスト」を作る薄いアダプタ。ROS非依存。
//   - 占有セルからの距離 d に応じてコスト(0..1)を付ける (1.0 = 衝突)
//   - cost(x, y) でワールド座標からコストを引く
//   - 範囲外・未知セルは「自由」扱い(観測した範囲の外は何も分からないので罰しない)
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace mppi_path_planner {

class CostMap {
 public:
  CostMap() = default;

  // 格子の並び: data[iy * width + ix]、(0,0)セルの左下隅が (origin_x, origin_y)
  //   data: -1=未知, 0=空き, 100=占有  (GridData と同じ)
  static CostMap fromGrid(const std::vector<int8_t>& data, int width, int height, double resolution,
                          double origin_x, double origin_y, int occupied_thresh = 65) {
    CostMap m;
    m.w_ = width; m.h_ = height; m.res_ = resolution; m.ox_ = origin_x; m.oy_ = origin_y;
    m.occ_.assign(static_cast<size_t>(width) * height, 0);
    m.cost_.assign(m.occ_.size(), 0.0f);
    for (size_t i = 0; i < data.size() && i < m.occ_.size(); ++i) m.occ_[i] = data[i] >= occupied_thresh;
    return m;
  }

  // 占有セルからの距離 d[m] をもとにコスト(0..1)を作る
  //   d <= robot_radius        : 1.0 (ロボット中心がここに来たら衝突)
  //   robot_radius < d <= infl : exp(-cost_scaling * (d - robot_radius))  (最大0.99)
  //   d > inflation_radius     : 0
  // 占有セル数 × (膨張半径/解像度)² の計算量。地図更新のたびに呼べる程度の軽さ
  void inflate(double robot_radius, double inflation_radius, double cost_scaling) {
    if (empty()) return;
    const int R = static_cast<int>(std::ceil(inflation_radius / res_));
    struct Off { int dx, dy; float d; };
    std::vector<Off> stencil;
    for (int dy = -R; dy <= R; ++dy)
      for (int dx = -R; dx <= R; ++dx) {
        const double d = std::hypot(dx, dy) * res_;
        if (d <= inflation_radius) stencil.push_back({dx, dy, static_cast<float>(d)});
      }

    std::vector<float> dist(occ_.size(), 1e9f);
    for (int iy = 0; iy < h_; ++iy)
      for (int ix = 0; ix < w_; ++ix) {
        if (!occ_[idx(ix, iy)]) continue;
        for (const auto& o : stencil) {
          const int nx = ix + o.dx, ny = iy + o.dy;
          if (nx < 0 || ny < 0 || nx >= w_ || ny >= h_) continue;
          float& dd = dist[idx(nx, ny)];
          dd = std::min(dd, o.d);
        }
      }

    for (size_t i = 0; i < cost_.size(); ++i) {
      const double d = dist[i];
      if (d <= robot_radius)          cost_[i] = 1.0f;
      else if (d <= inflation_radius) cost_[i] = static_cast<float>(
                                          std::min(0.99, std::exp(-cost_scaling * (d - robot_radius))));
      else                            cost_[i] = 0.0f;
    }
  }

  // ワールド座標 → コスト。範囲外は 0 (未観測)
  double cost(double x, double y) const {
    const int ix = static_cast<int>(std::floor((x - ox_) / res_));
    const int iy = static_cast<int>(std::floor((y - oy_) / res_));
    if (ix < 0 || iy < 0 || ix >= w_ || iy >= h_) return 0.0;
    return cost_[idx(ix, iy)];
  }

  // 可視化用: コストを OccupancyGrid の data (0..100) に変換
  std::vector<int8_t> toOccupancyData() const {
    std::vector<int8_t> d(cost_.size());
    for (size_t i = 0; i < cost_.size(); ++i)
      d[i] = static_cast<int8_t>(std::lround(std::clamp(cost_[i], 0.0f, 1.0f) * 100.0f));
    return d;
  }

  bool empty() const { return w_ == 0 || h_ == 0; }
  int width() const { return w_; }
  int height() const { return h_; }
  double resolution() const { return res_; }
  double originX() const { return ox_; }
  double originY() const { return oy_; }
  const std::vector<float>& costs() const { return cost_; }

 private:
  size_t idx(int ix, int iy) const { return static_cast<size_t>(iy) * w_ + ix; }

  int w_ = 0, h_ = 0;
  double res_ = 0.05, ox_ = 0.0, oy_ = 0.0;
  std::vector<uint8_t> occ_;
  std::vector<float> cost_;
};

}  // namespace mppi_omni