#ifndef MPPI_CORE_HPP_
#define MPPI_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <vector>

#include "costmap.hpp"

namespace mppi_path_planner
{
    /// @brief 状態
    struct State
    {
        double x = 0.0;
        double y = 0.0;
        double theta = 0.0;
    };

    /// @brief 制御入力
    struct ControlInput
    {
        double vx = 0.0;
        double vy = 0.0;
        double omega = 0.0;
    };

    /// @brief MPPIのパラメータ
    struct MppiParams
    {
        // 予測ステップ数
        int horizon = 50;
        // サンプル数
        int num_samples = 1000; 
        // 時間間隔
        double dt = 0.1;
        // 温度パラメータ。小さいと最良サンプル寄り、大きいと平均より
        double lambda = 10.0;

        // 探索ノイズの標準偏差
        ControlInput sigma = {0.3, 0.3, 0.8};

        double input_cost_gain = 1.0;

        // 入力制約
        double v_max = 1.0;
        double omega_max = 2.0;

        // ステージコスト
        // ゴールまでの距離
        double stage_goal_weight = 1.0;
        // ゴール姿勢との角度差
        double stage_yaw_weight = 0.5;

        // 終端コスト
        // ゴールまでの距離
        double terminal_goal_weight = 10.0;
        // ゴール姿勢との角度差
        double terminal_yaw_weight = 3.0;

        // コストマップに掛ける重み。大きいと障害物から大きく離れる
        double costmap_weight = 5.0;

        // 衝突判定した際のコスト
        double collision_cost = 1000.0;
    };

    /// @brief ３輪オムニのモデルにおける状態の更新
    /// @param state 元の状態
    /// @param u 制御入力
    /// @param dt 時間間隔[s]
    /// @return dt秒後の状態
    State step(const State& state, const ControlInput& u, double dt) 
    {
        const auto cos_theta = std::cos(state.theta);
        const auto sin_theta = std::sin(state.theta);
        State n;
        n.x     = state.x + (u.vx * cos_theta - u.vy * sin_theta) * dt;
        n.y     = state.y + (u.vx * sin_theta + u.vy * cos_theta) * dt;
        n.theta = state.theta + u.omega * dt;
        return n;
    }

    /// @brief 制御入力の上限を与える
    /// @param u 制御入力
    /// @param velocity_max 最大並進速度
    /// @param omega_max 最大回転速度
    /// @return 制御入力
    ControlInput clampControl(ControlInput u, const double velocity_max, const double omega_max)
    {
        u.omega = std::clamp(u.omega, -omega_max, omega_max);
        const double n = std::hypot(u.vx, u.vy);

        if (n > velocity_max)
        {
            u.vx *= velocity_max / n; 
            u.vy *= velocity_max / n; 
        }
        return u;
    }

    /// @brief MPPIにより最適化された経路を計算する
    class Mppi
    {
        public:
        /// @brief コンストラクタ
        /// @param p パラメータ
        /// @param seed 乱数生成のシード値
        explicit Mppi(const MppiParams& p = MppiParams(), uint32_t seed = 42):
            params_(p),rng_(seed), U_(p.horizon){}

        /// @brief MPPIを計算する
        /// @param x0 現在の状態
        ControlInput compute(const State& x0)
        {
            const auto K = params_.num_samples;
            const auto T = params_.horizon;

            trajs_.clear();
            eps_.clear();
            trajs_.resize(K*T);
            eps_.resize(K*T);
            costs_.assign(K, 0.0);
            weights_.assign(K, 0.0);

            // 標準正規分布
            std::normal_distribution<double> unit(0.0, 1.0);

            // K本の入力列をサンプリング
            for(int k = 0; k < K; k++)
            {
                auto x = x0;
                double S = 0.0;

                ControlInput prev_u = last_output_;
                // Tまでモデルをstepする
                for(int t = 0; t < T; t++)
                {
                    // 制御入力をサンプリング
                    ControlInput u = {
                        U_[t].vx + params_.sigma.vx * unit(rng_),
                        U_[t].vy + params_.sigma.vy * unit(rng_),
                        U_[t].omega + params_.sigma.omega * unit(rng_)
                    };
                    
                    // 制御入力に制約条件を付与
                    u = clampControl(u, params_.v_max, params_.omega_max);

                    const size_t i = k * T + t;

                    // ノイズ列を更新
                    eps_[i] = {
                        u.vx - U_[t].vx,
                        u.vy - U_[t].vy,
                        u.omega - U_[t].omega,
                    };

                    // サンプリングした入力により状態を更新する
                    x = step(x, u, params_.dt);
                    // サンプリング軌跡を保存
                    trajs_[i] = x;
                    // ステージコストを加算
                    S += stage_cost(x);
                    S += params_.input_cost_gain * input_cost(u, prev_u);
                    prev_u = u;
                }
                // 終端コストを加算
                S += terminal_cost(x);
                costs_[k] = S;
            }

            // 最小コスト（つまり最も良いサンプルのコスト）
            const auto min_cost = *std::min_element(costs_.begin(), costs_.end());
            double eta = 0.0;

            // 重みを計算する
            for(int k = 0; k < K; k++)
            {
                // lambdaが大きいほど、重みは大きくなる
                // つまりlambdaが大きいほど、平均よりである
                weights_[k] = std::exp(- (costs_[k] - min_cost) / params_.lambda);
                eta += weights_[k];
            }
            for(auto& w : weights_)
            {
                w /= eta;
            }

            // 各ステップの入力を更新する
            for(int t = 0; t < T; t++)
            {
                ControlInput d;
                for(int k = 0; k < K; k++)
                {
                    const auto eps = eps_[k * T + t];
                    d.vx += weights_[k] * eps.vx;
                    d.vy += weights_[k] * eps.vy;
                    d.omega += weights_[k] * eps.omega;
                }

                // 入力列の更新
                U_[t].vx += d.vx;
                U_[t].vy += d.vy;
                U_[t].omega += d.omega;

                // 更新後でも最大速度の制約は守らせる
                U_[t] = clampControl(U_[t], params_.v_max, params_.omega_max);
            }

            // 最適化経路を計算する
            optimal_.resize(T);
            State x = x0;
            for(int t = 0; t < T; t++)
            {
                x = step(x, U_[t], params_.dt);
                optimal_[t] = x;
            }

            const auto u0 = U_[0];
            last_output_ = u0;
            // 入力列を１ステップずらす
            for(int t = 0; t+1 < T; t++)
            {
                U_[t] = U_[t+1];
            }

            return u0;
        }

        /// @brief 最適化経路を取得する
        /// @return 最適化経路
        std::vector<State> get_optimal_path()
        {
            return optimal_;
        }
        
        /// @brief サンプリングされた経路のうちひとつを取得する
        /// @param k 経路の番号というかインデックス
        /// @return 経路
        std::vector<State> get_sample_path(int k) const
        {
            if(k < 0) return {};
            const size_t first = static_cast<size_t>(k) * params_.horizon;
            if(first >= trajs_.size()) return {};
            const size_t last = std::min(first + params_.horizon, trajs_.size());

            return std::vector<State>(trajs_.begin() + first, trajs_.begin() + last);
        }

        /// @brief サンプル数を取得する
        int num_samples() const
        {
            return params_.num_samples;
        }

        /// @brief 目標値を設定する
        /// @param goal_state 目標位置とその場所での姿勢
        void set_goal(const State& goal_state)
        {
            goal_state_ = goal_state;
        }

        /// @brief 障害物判定用の地図を設定する
        /// @param costmap 地図
        void set_costmap(std::shared_ptr<const CostMap> costmap)
        {
            costmap_ = std::move(costmap);
        }

        /// @brief 制御入力列を初期化する
        void reset()
        {
            std::fill(U_.begin(), U_.end(), ControlInput{});
            last_output_ = {0.0, 0.0, 0.0};
        }

        private:
        double stage_cost(const State& s) const
        {
            const auto dx = s.x - goal_state_.x;
            const auto dy = s.y - goal_state_.y;
            const auto distance = std::hypot(dx, dy);
            const auto dtheta = std::abs(std::remainder(s.theta - goal_state_.theta, 2 * M_PI));

            auto cost = params_.stage_goal_weight * distance + params_.stage_yaw_weight * dtheta;

            if(costmap_)
            {
                const auto occ = costmap_->cost(s.x, s.y);
                
                if(occ >= 1.0) //　完全な衝突
                {
                    cost += params_.collision_cost;
                }
                else 
                {
                    cost += params_.costmap_weight * occ;
                }
            }

            return cost;
        }

        /// @brief 終端コストを計算する
        /// @param s 終端の状態
        /// @return 終端コスト
        double terminal_cost(const State& s) const
        {
            const auto dx = s.x - goal_state_.x;
            const auto dy = s.y - goal_state_.y;
            const auto distance = std::hypot(dx, dy);
            const auto dtheta = std::abs(std::remainder(s.theta - goal_state_.theta, 2 * M_PI));

            return params_.terminal_goal_weight * distance + params_.terminal_yaw_weight * dtheta;
        }

        /// @brief 入力の変化率をコストに反映する
        /// @param U 現在の制御入力
        /// @param u １ステップ前の制御入力
        /// @return コスト
        double input_cost(const ControlInput& U, const ControlInput& u) const
        {
            return std::abs(U.vx - u.vx) + std::abs(U.vy - u.vy) + std::abs(U.omega - u.omega);
        }

        // 正規分布の生成に使う
        std::mt19937 rng_;
        // パラメータ
        MppiParams params_;
        // 入力列
        std::vector<ControlInput> U_;
        // 目的地
        State goal_state_;
        // コストマップ
        std::shared_ptr<const CostMap> costmap_;
        // サンプル軌跡と最適化軌跡
        // サンプル軌跡はK*Tのサイズで扱う
        std::vector<State> trajs_, optimal_;
        // 制約を適用したノイズ
        std::vector<ControlInput> eps_;
        // 重み
        std::vector<double> weights_, costs_;
        // 前回の出力を保持する用途
        ControlInput last_output_ = {0.0, 0.0, 0.0};
    };
}

#endif