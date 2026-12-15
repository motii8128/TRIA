#ifndef MPPI_MOTOR_HPP_
#define MPPI_MOTOR_HPP_

#include <cmath>
#include <cstdint>
#include <algorithm>
#include <random>
#include <vector>


namespace machine_controller
{
    constexpr double RPM_TO_RADIAN = 2.0 * M_PI / 60.0;

    struct MotorParams
    {
        double kt = 0.18;                      // [N·m/A]
        double j = 0.0868 * 0.05278;           // [kg·m²]  (≒4.58e-3)
        double b = 0.0868;                     // [N·m·s/rad]
        double coulomb = 0.02;                 // [N·m] 要同定（仮値）
        double coulomb_eps = 0.5;              // [rad/s] tanh の滑らかさ
        double i_max = 5.6;                    // [A] 連続定格 1N·m / 0.18 ≒ 5.6A（C610上限は10A）
        double omega_max = 500.0 * RPM_TO_RADIAN;
    };

    struct MotorState
    {
        double position = 0.0;
        double velocity = 0.0;
    };

    class MotorModel
    {
        public:
        MotorState state_;
        explicit MotorModel(const MotorParams& p = MotorParams(), const MotorState& s = MotorState()) 
        : params_(p), state_(s){}

        void step(double i_cmd, double dt, double load = 0.0)
        {
            const auto i = std::clamp(i_cmd, -params_.i_max, params_.i_max);

            // 総トルク = トルク定数x電流 - 粘性抵抗x速度 - クーロン摩擦 - 外乱トルク
            const double tau = params_.kt * i - params_.b * state_.velocity - params_.coulomb * std::tanh(state_.velocity / params_.coulomb_eps) - load;
            // J dw/dt = tauから前進差分による数値微分で更新式を計算
            state_.velocity += dt * tau / params_.j;
            state_.velocity = std::clamp(state_.velocity, -params_.omega_max, params_.omega_max);
            state_.position += dt * state_.velocity;
        }

        private:
        MotorParams params_;
    };

    struct MppiParams
    {
        // 予測ステップ数
        int horizon = 100;
        // サンプル数
        int num_samples = 100; 
        // 時間間隔
        double dt = 0.01;
        // 温度パラメータ。小さいと最良サンプル寄り、大きいと平均より
        double lambda = 10.0;
        // 探索ノイズの標準偏差
        double sigma = 1.0;
        // 入力制約
        double i_max = 5.6;

        // ステージコスト
        // ゴールまでの距離
        double stage_goal_weight = 10.0;
        // 速度を出しているほどコストが大きくなる
        double stage_velocity_weight = 0.0;
        // 終端コスト
        // ゴールまでの距離
        double terminal_goal_weight = 100.0;
        // 終端速度が大きいほどコストが大きくなる
        double terminal_velocity_weight = 10.0;

        // 入力コスト
        //　前入力からの変化が大きいとこのコストが大きくなる
        double accel_weight = 0.01;

        // 移動していい最大位置と最小位置
        double max_position = 1.0; 
        double min_position = -1.0;
        // この最大位置をオーバーしたときのコストの重み
        double over_position_weight = 1000.0;
    };

    /// @brief MPPIによりモーターを電流制御する
    class MotorMppi
    {
        public:
        /// @brief コンストラクタ
        /// @param p パラメータ
        /// @param seed 乱数生成器のシード値
        explicit MotorMppi(const MotorParams& motor_params = MotorParams(), const MppiParams& p = MppiParams(), uint32_t seed = 42):
        params_(p), rng_(seed),U_(p.horizon),motor_params_(motor_params)
        {
            goal_state_ = 0.0;
            last_output_ = 0.0;
        }

        double compute(const MotorState& x0, const double& t_load)
        {
            const auto K = params_.num_samples;
            const auto T = params_.horizon;
            eps_.clear();
            eps_.resize(K*T);
            costs_.assign(K, 0.0);
            weights_.assign(K, 0.0);

            // 標準正規分布
            std::normal_distribution<double> unit(0.0, 1.0);

            // k本の入力列をサンプリング
            for(size_t k = 0; k < K; k++)
            {
                auto x = MotorModel(motor_params_, x0);
                auto S = 0.0;

                auto prev_u = last_output_;
                // 0からTまでモデルを更新＆ステージコスト計算
                for(size_t t = 0; t < T; t++)
                {
                    auto u = U_[t] + params_.sigma * unit(rng_);
                    u = std::clamp(u, -params_.i_max, params_.i_max);

                    const auto i = k * T + t;

                    // ノイズ列に入力に加えたノイズを代入
                    eps_[i] = u - U_[t];

                    // サンプリングした入力により状態を更新する
                    x.step(u, params_.dt, t_load);

                    S += stage_cost(x.state_) + input_cost(u, prev_u);
                    prev_u = u;
                }

                S += terminal_cost(x.state_);
                costs_[k] = S;
            }

            const auto max_cost = *std::max_element(costs_.begin(), costs_.end());
            const auto min_cost = *std::min_element(costs_.begin(), costs_.end());
            const auto spread = std::max(max_cost - min_cost, 1e-6);
            auto eta = 0.0;

            // 重みを計算する
            for(int k = 0; k < K; k++)
            {
                // lambdaが大きいほど、重みは大きくなる
                // つまりlambdaが大きいほど、平均よりである
                weights_[k] = std::exp(- (costs_[k] - min_cost) / (params_.lambda * spread));
                eta += weights_[k];
            }
            for(auto& w : weights_)
            {
                w /= eta;
            }

            for(size_t t = 0; t < T; t++)
            {
                auto d = 0.0;
                for(size_t k = 0; k < K; k++)
                {
                    const auto eps = eps_[k * T + t];
                    d += weights_[k] * eps;
                }

                U_[t] += d;
                U_[t] = std::clamp(U_[t], -params_.i_max, params_.i_max);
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

        /// @brief ゴール位置を設定する
        /// @param goal_state 
        void set_goal(const double& goal_state)
        {
            goal_state_ = goal_state;
        }

        void reset()
        {
            std::fill(U_.begin(), U_.end(), 0.0);
            last_output_ = 0.0;
        }

        MppiParams get_mppi_params() const
        {
            return params_;
        }

        private:
        double input_cost(double u, double prev_u) const
        {
            const auto du = u - prev_u;
            return params_.accel_weight * du * du;
        }

        double stage_cost(const MotorState& s) const
        {

            const auto delta_position = goal_state_ - s.position;

            const auto position_cost = params_.stage_goal_weight * delta_position * delta_position;
            const auto velocity_cost = params_.stage_velocity_weight * s.velocity * s.velocity;

            auto cost = position_cost + velocity_cost;

            if(s.position > params_.max_position || s.position < params_.min_position)
            {
                cost += params_.over_position_weight;
            }

            return cost;
        }

        double terminal_cost(const MotorState& s) const
        {
            const auto delta_position = goal_state_ - s.position;

            const auto position_cost = params_.terminal_goal_weight * delta_position * delta_position;

            const auto velocity_cost = params_.terminal_velocity_weight * s.velocity * s.velocity;

            auto cost = position_cost + velocity_cost;

            if(s.position > params_.max_position || s.position < params_.min_position)
            {
                cost += params_.over_position_weight;
            }

            return cost;
        }

        // 正規分布の生成に使う
        std::mt19937 rng_;
        // MPPIパラメータ
        MppiParams params_;
        // モーターパラメータ
        MotorParams motor_params_;
        // 入力列
        std::vector<double> U_;
        // 目的地
        double goal_state_;
        // 制約を適用したノイズ
        std::vector<double> eps_;
        // 重み、コスト
        std::vector<double> weights_, costs_;
        // 前回の出力を保持する用途
        double last_output_;
    };
}

#endif