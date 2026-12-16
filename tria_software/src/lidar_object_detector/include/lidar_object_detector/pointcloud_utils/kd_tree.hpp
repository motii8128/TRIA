#ifndef TRIA_LOCALIZATION_KD_TREE_HPP_
#define TRIA_LOCALIZATION_KD_TREE_HPP_

#include <array>
#include <vector>
#include <algorithm>
#include <numeric>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "common_define.hpp"

#define NONE SIZE_MAX

namespace lidar_object_detector
{
    struct KdNode
    {
        Point point;
        size_t index;  // 元の点群における添字
        size_t left;
        size_t right;
        size_t axis;   // 0 for x-axis, 1 for y-axis

        KdNode(const Point& point_, const size_t index_, const size_t left_, const size_t right_, const size_t axis_)
        : point(point_), index(index_), left(left_), right(right_), axis(axis_) {}

        KdNode() = default;
    };

    class KdTree
    {
        public:
        KdTree() = default;

        /// ２次元点群を渡して初期化する（points は並べ替えられない）
        /// radius_search が返す index は、ここで渡した points の添字に対応する
        KdTree(const Points& points)
        {
            nodes_.clear();
            nodes_.reserve(points.size());

            std::vector<size_t> indices(points.size());
            std::iota(indices.begin(), indices.end(), static_cast<size_t>(0));

            root_ = build(points, indices, 0, indices.size(), 0);
        }

        /// 半径 radius 以内にある点の「元の点群での添字」を返す
        std::vector<size_t> radius_search(const Point& target, double radius) const
        {
            std::vector<size_t> result;

            if(root_ == NONE || radius < 0.0) return result;

            const auto radius_squared = radius * radius;

            radius_search_rec(root_, target, radius_squared, result);

            return result;
        }

        private:
        std::vector<KdNode> nodes_;
        size_t root_ = NONE;

        // indices の [begin, end) 区間を使ってサブツリーを構築する
        size_t build(const Points& points, std::vector<size_t>& indices,
                     size_t begin, size_t end, size_t depth)
        {
            if(begin >= end) return NONE;

            const size_t axis = depth % 2;
            const size_t mid = begin + (end - begin) / 2;

            std::nth_element(
                indices.begin() + begin, indices.begin() + mid, indices.begin() + end,
                [&points, axis](const size_t a, const size_t b){
                    return points[a][axis] < points[b][axis];
                }
            );

            // 中央の点のノードを作成
            const size_t median_index = indices[mid];
            const size_t node_index = nodes_.size();
            nodes_.emplace_back(points[median_index], median_index, NONE, NONE, axis);

            const auto left_child = build(points, indices, begin, mid, depth + 1);
            const auto right_child = build(points, indices, mid + 1, end, depth + 1);

            nodes_[node_index].left = left_child;
            nodes_[node_index].right = right_child;

            return node_index;
        }

        void radius_search_rec(std::size_t node_index, const Point& target, double radius_squared,
                               std::vector<size_t>& result) const
        {
            if(node_index == NONE) return;

            const auto& node = nodes_[node_index];

            // ターゲットと現在のノードの距離を計算
            const auto dx = node.point[0] - target[0];
            const auto dy = node.point[1] - target[1];
            const auto distance = dx * dx + dy * dy;

            if(distance <= radius_squared)
            {
                result.push_back(node.index);
            }

            // 分割軸方向の距離
            const double diff = node.point[node.axis] - target[node.axis];

            // 近い側を先に探索
            const auto next = diff > 0.0 ? node.left : node.right;
            // 反対側
            const auto other = diff > 0.0 ? node.right : node.left;

            radius_search_rec(next, target, radius_squared, result);

            if(diff * diff <= radius_squared)
            {
                radius_search_rec(other, target, radius_squared, result);
            }
        }
    };
}

#endif