// 3輪オムニ(ホロノミック)用の MPPI コア。ROS非依存 / C++17標準ライブラリのみ。
// 入力は機体座標系の速度 (vx, vy, ω)。コストは「ゴールまでの直線距離 + ゴール姿勢 + コストマップ」。
// 迂回は考えない(ゴール方向に障害物を避けながら進む局所制御)。
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <vector>

#include "costmap.hpp"

namespace omni_mppi {

struct State   { double x = 0.0, y = 0.0, theta = 0.0; };
struct Control { double vx = 0.0, vy = 0.0, w = 0.0; };   // 機体座標系 [m/s],[m/s],[rad/s]

struct Params {
  int    horizon     = 50;     // T: 予測ステップ数
  int    num_samples = 1500;   // K: サンプル軌道数
  double dt          = 0.1;    // [s]
  double lambda      = 10.0;   // 温度λ: 小さいと最良サンプル寄り、大きいと平均寄り

  // 探索ノイズの標準偏差
  double sigma_vx = 0.3, sigma_vy = 0.3, sigma_w = 0.8;
  double control_cost_gain = 0.02;   // 制御コスト項 γ = λ * gain (0で無効)。大きいと名目入力から離れにくく遅くなる

  // 入力制約
  double v_max = 1.0;                // 並進速度ノルム √(vx²+vy²) の上限
  double w_max = 2.0;
  // 加速度制限 (ロールアウト内で、直前の指令からの変化量を a*dt 以下に制限する。0以下で無効)
  double a_max     = 1.0;            // 並進(vx, vy 各軸)の加速度上限 [m/s²]
  double alpha_max = 4.0;            // 角加速度の上限 [rad/s²]

  // コスト重み
  double w_goal         = 1.0;       // ステージ: ゴールまでの距離
  double w_terminal     = 10.0;      // 終端: ゴールまでの距離
  double w_yaw          = 0.5;       // ステージ: ゴール姿勢との角度差 [rad]
  double w_terminal_yaw = 3.0;       // 終端: 同上
  double w_costmap      = 5.0;       // コストマップ(0..1)に掛ける重み。大きいと障害物から大きく離れる
  double collision_cost = 1000.0;    // コストマップが 1.0(衝突)のセルに入ったときの加算
};

class MPPIController {
 public:
  explicit MPPIController(const Params& p = Params(), uint32_t seed = 42)
      : p_(p), rng_(seed), U_(p.horizon) {}

  void setGoal(double x, double y, double yaw = 0.0) { gx_ = x; gy_ = y; gyaw_ = yaw; }
  // 膨張済みコストマップ。共有ポインタなので毎周期差し替えても安価
  void setCostMap(std::shared_ptr<const CostMap> m) { costmap_ = std::move(m); }
  void reset() { std::fill(U_.begin(), U_.end(), Control{}); u_prev_ = Control{}; }
  // 加速度制限の基準となる「現在の速度」。実機では計測速度(odomのtwist)を毎周期渡すと
  // 実際の応答と整合する。呼ばなければ直前に出力した指令を基準にする
  void setPrevControl(const Control& u) { u_prev_ = u; }

  // ロボットモデル: 機体座標の速度をワールドへ回転して積分 (オイラー)
  static State step(const State& s, const Control& u, double dt) {
    const double c = std::cos(s.theta), sn = std::sin(s.theta);
    State n;
    n.x     = s.x + (u.vx * c - u.vy * sn) * dt;
    n.y     = s.y + (u.vx * sn + u.vy * c) * dt;
    n.theta = s.theta + u.w * dt;
    return n;
  }

  // 入力制約: ω のクリップ + 並進速度ノルム制限(ホイール速度上限の近似)
  Control clampControl(Control u) const {
    u.w = std::clamp(u.w, -p_.w_max, p_.w_max);
    const double n = std::hypot(u.vx, u.vy);
    if (n > p_.v_max) { u.vx *= p_.v_max / n; u.vy *= p_.v_max / n; }
    return u;
  }

  // 加速度制限: 直前の指令 prev からの変化量を a_max*dt / alpha_max*dt 以内にする
  Control limitRate(Control u, const Control& prev) const {
    if (p_.a_max > 0.0) {
      const double dv = p_.a_max * p_.dt;
      u.vx = std::clamp(u.vx, prev.vx - dv, prev.vx + dv);
      u.vy = std::clamp(u.vy, prev.vy - dv, prev.vy + dv);
    }
    if (p_.alpha_max > 0.0) {
      const double dw = p_.alpha_max * p_.dt;
      u.w = std::clamp(u.w, prev.w - dw, prev.w + dw);
    }
    return u;
  }

  // MPPI 1回分の最適化。最適制御列の先頭 u_0 を返す
  Control compute(const State& x0) {
    const int K = p_.num_samples, T = p_.horizon;
    trajs_.resize(static_cast<size_t>(K) * T);
    eps_.resize(static_cast<size_t>(K) * T);
    costs_.assign(K, 0.0);
    weights_.assign(K, 0.0);
    const double gamma = p_.lambda * p_.control_cost_gain;
    std::normal_distribution<double> unit(0.0, 1.0);

    // (1) K本の入力列をノイズ付きでサンプリングしてロールアウト
    for (int k = 0; k < K; ++k) {
      State x = x0;
      double S = 0.0;
      Control prev = u_prev_;                                  // 加速度制限の基準(サンプルごとに更新)
      for (int t = 0; t < T; ++t) {
        Control u = {U_[t].vx + p_.sigma_vx * unit(rng_),
                     U_[t].vy + p_.sigma_vy * unit(rng_),
                     U_[t].w  + p_.sigma_w  * unit(rng_)};
        u = limitRate(clampControl(u), prev);                  // 速度制約 → 加速度制限
        prev = u;
        const size_t i = static_cast<size_t>(k) * T + t;
        eps_[i] = {u.vx - U_[t].vx, u.vy - U_[t].vy, u.w - U_[t].w};   // 実効ノイズ(制約適用後)
        x = step(x, u, p_.dt);
        trajs_[i] = x;
        S += stageCost(x);
        S += gamma * (U_[t].vx * u.vx / (p_.sigma_vx * p_.sigma_vx) +
                      U_[t].vy * u.vy / (p_.sigma_vy * p_.sigma_vy) +
                      U_[t].w  * u.w  / (p_.sigma_w  * p_.sigma_w));
      }
      S += p_.w_terminal * goalDist(x) + p_.w_terminal_yaw * std::abs(yawError(x));
      costs_[k] = S;
    }

    // (2) 重み: w_k ∝ exp(-(S_k - S_min)/λ)   (S_min を引くのは数値安定化)
    const double smin = *std::min_element(costs_.begin(), costs_.end());
    double eta = 0.0;
    for (int k = 0; k < K; ++k) {
      weights_[k] = std::exp(-(costs_[k] - smin) / p_.lambda);
      eta += weights_[k];
    }
    double sq = 0.0;
    for (auto& w : weights_) { w /= eta; sq += w * w; }
    ess_ = 1.0 / sq;                                   // 有効サンプル数 (1〜K)

    // (3) 入力列の更新: U_t += Σ_k w_k * ε_k,t   (先頭から順に速度制約・加速度制限を満たすようにする)
    Control prev = u_prev_;
    for (int t = 0; t < T; ++t) {
      Control d;
      for (int k = 0; k < K; ++k) {
        const Control& e = eps_[static_cast<size_t>(k) * T + t];
        d.vx += weights_[k] * e.vx;
        d.vy += weights_[k] * e.vy;
        d.w  += weights_[k] * e.w;
      }
      U_[t] = limitRate(clampControl({U_[t].vx + d.vx, U_[t].vy + d.vy, U_[t].w + d.w}), prev);
      prev = U_[t];
    }

    // 可視化用: 更新後の最適軌道
    optimal_.resize(T);
    State x = x0;
    for (int t = 0; t < T; ++t) { x = step(x, U_[t], p_.dt); optimal_[t] = x; }

    // (4) 先頭を出力し、列を1ステップ前にずらす(warm start)
    const Control u0 = U_[0];
    u_prev_ = u0;                                              // 次周期の加速度制限の基準
    for (int t = 0; t + 1 < T; ++t) U_[t] = U_[t + 1];
    return u0;
  }

  double goalDist(const State& s) const { return std::hypot(s.x - gx_, s.y - gy_); }
  double yawError(const State& s) const {                 // -π..π
    const double d = s.theta - gyaw_;
    return std::atan2(std::sin(d), std::cos(d));
  }
  bool goalReached(const State& s, double pos_tol = 0.1, double yaw_tol = 0.1) const {
    return goalDist(s) < pos_tol && std::abs(yawError(s)) < yaw_tol;
  }

  // --- 可視化・解析用アクセサ ---
  const Params& params() const { return p_; }
  const State& sampleState(int k, int t) const { return trajs_[static_cast<size_t>(k) * p_.horizon + t]; }
  const std::vector<double>& costs() const   { return costs_; }
  const std::vector<double>& weights() const { return weights_; }
  const std::vector<State>& optimalTrajectory() const { return optimal_; }
  double ess() const { return ess_; }

 private:
  double stageCost(const State& s) const {
    double c = p_.w_goal * goalDist(s) + p_.w_yaw * std::abs(yawError(s));
    if (costmap_) {
      const double m = costmap_->cost(s.x, s.y);           // 0..1, 1.0 は衝突
      c += (m >= 1.0) ? p_.collision_cost : p_.w_costmap * m;
    }
    return c;
  }

  Params p_;
  std::mt19937 rng_;
  std::vector<Control> U_;                // 名目入力列
  Control u_prev_;                        // 直前に出した指令(加速度制限の基準)
  double gx_ = 0.0, gy_ = 0.0, gyaw_ = 0.0;
  std::shared_ptr<const CostMap> costmap_;
  std::vector<State>   trajs_, optimal_;  // trajs_ は K*T のフラット配列
  std::vector<Control> eps_;
  std::vector<double>  costs_, weights_;
  double ess_ = 0.0;
};

}  // namespace mppi_omni