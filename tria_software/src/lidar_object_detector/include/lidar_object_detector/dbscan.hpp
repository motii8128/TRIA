#ifndef DBSCAN_HPP_
#define DBSCAN_HPP_

#include "pointcloud_utils/common_define.hpp"
#include "pointcloud_utils/kd_tree.hpp"

#include <vector>

namespace lidar_object_detector
{
    using Clusters = std::vector<Points>;

    class DBSCAN
    {
        public:
        explicit DBSCAN(double eps = 0.1, size_t min_pts = 2)
        :eps_(eps), min_points_num_(min_pts){};

        Clusters compute(const Points& points)
        {
            const auto point_num = points.size();

            Clusters clusters;

            std::vector<bool> visited(point_num, false);

            KdTree kdtree(points);

            for(size_t i = 0; i < point_num; i++)
            {
                if(visited[i]) continue;

                visited[i] = true;

                auto neighbors = kdtree.radius_search(points[i], eps_);

                if(neighbors.size() < min_points_num_) continue;

                for(const auto neighbor : neighbors)
                {
                    if(!visited[neighbor])
                    {
                        visited[neighbor] = true;

                        auto additional_neighbors = kdtree.radius_search(points[neighbor], eps_);

                        if(additional_neighbors.size() >= min_points_num_)
                        {
                            neighbors.insert(neighbors.end(), additional_neighbors.begin(), additional_neighbors.end());
                        }
                    }
                }

                Points cluster;
                cluster.reserve(neighbors.size());

                for(const auto neighbor : neighbors)
                {
                    cluster.push_back(points[neighbor]);
                }

                clusters.push_back(cluster);
            }
            return clusters;
        }

        private:
        double eps_;
        size_t min_points_num_;
    };
}

#endif