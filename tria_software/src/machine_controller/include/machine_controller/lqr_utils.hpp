#ifndef LQR_UTILS_HPP_
#define LQR_UTILS_HPP_

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace machine_controller
{
    namespace lqr
    {
        // ------------------------------------------------------------
        // モーターモデル
        //   出力軸基準の 1 慣性モデル
        //     J dω/dt = Kt i - b ω - τ_load
        //     dθ/dt   = ω
        //   状態: θ[rad], ω[rad/s]（いずれも減速後の出力軸）
        //   入力: i[A]（C610 への指令電流）
        // ------------------------------------------------------------
        struct MotorParams
        {
            double kt = 0.18;               // トルク定数 [N·m/A] (M2006 P36 出力軸)
            double j = 0.0868 * 0.05278;    // 慣性モーメント [kg·m²]
            double b = 0.0868;              // 粘性摩擦係数 [N·m·s/rad]
            double i_max = 5.6;             // 指令電流の上限 [A]（C610の上限は10A）
        };

        // LQR の重み
        //   状態 = [位置誤差, 速度誤差, 位置誤差の積分]
        struct LqrWeights
        {
            double q_position = 100.0;  // 位置誤差 [rad] の重み
            double q_velocity = 1.0;    // 速度誤差 [rad/s] の重み
            double q_integral = 100.0;  // 積分 [rad·s] の重み（0 で積分なし）
            double r_current = 1.0;     // 電流 [A] の重み
        };

        using Matrix3d = Eigen::Matrix3d;
        using Vector3d = Eigen::Vector3d;
        using RowVector3d = Eigen::RowVector3d;

        struct DiscreteModel
        {
            Matrix3d A = Matrix3d::Identity();
            Vector3d B = Vector3d::Zero();
        };

        /// @brief 連続系モデルを零次ホールドで離散化し、積分器を付加した拡大系を返す
        /// @param p モーターパラメータ
        /// @param dt 制御周期 [s]
        inline DiscreteModel discretize(const MotorParams& p, double dt)
        {
            if(dt <= 0.0 || p.j <= 0.0 || p.kt <= 0.0)
            {
                throw std::invalid_argument("dt, J, Kt は正の値である必要があります");
            }

            const double a = p.b / p.j;   // 1/時定数
            const double g = p.kt / p.j;  // 入力ゲイン

            double phi;   // e^{-a dt}
            double psi;   // ∫_0^dt e^{-a s} ds
            double chi;   // ∫_0^dt ∫_0^s e^{-a r} dr ds

            if(std::abs(a * dt) < 1e-9)
            {
                // 粘性がほぼ 0 の場合は二重積分器
                phi = 1.0;
                psi = dt;
                chi = 0.5 * dt * dt;
            }
            else
            {
                phi = std::exp(-a * dt);
                psi = (1.0 - phi) / a;
                chi = (dt - psi) / a;
            }

            DiscreteModel m;
            // x = [θ, ω, z],  z_{k+1} = z_k + dt * θ_k
            m.A << 1.0, psi, 0.0,
                   0.0, phi, 0.0,
                   dt,  0.0, 1.0;
            m.B << g * chi, g * psi, 0.0;
            return m;
        }

        /// @brief 離散時間リカッチ方程式を反復法で解く
        /// @return 解 P
        inline Matrix3d solve_dare(
            const Matrix3d& A, const Vector3d& B, const Matrix3d& Q, double R,
            int max_iterations = 200000, double tolerance = 1e-10)
        {
            Matrix3d P = Q;
            for(int k = 0; k < max_iterations; k++)
            {
                const double s = R + (B.transpose() * P * B)(0, 0);
                const RowVector3d BtPA = B.transpose() * P * A;
                const Matrix3d P_next = Q + A.transpose() * P * A - BtPA.transpose() * BtPA / s;

                const double diff = (P_next - P).cwiseAbs().maxCoeff();
                P = P_next;
                if(diff < tolerance * std::max(1.0, P.cwiseAbs().maxCoeff()))
                {
                    return P;
                }
            }
            throw std::runtime_error("リカッチ方程式が収束しませんでした。重みを見直してください");
        }

        /// @brief 最適フィードバックゲイン K（u = -K x）を求める
        inline RowVector3d compute_gain(const DiscreteModel& m, const LqrWeights& w)
        {
            if(w.r_current <= 0.0)
            {
                throw std::invalid_argument("r_current は正の値である必要があります");
            }

            Matrix3d Q = Matrix3d::Zero();
            Q(0, 0) = w.q_position;
            Q(1, 1) = w.q_velocity;
            Q(2, 2) = w.q_integral;

            if(w.q_integral <= 0.0)
            {
                // 積分なし: 2 状態だけで解く（積分状態は可検出でないため）
                Eigen::Matrix2d A2 = m.A.topLeftCorner<2, 2>();
                Eigen::Vector2d B2 = m.B.head<2>();
                Eigen::Matrix2d Q2 = Q.topLeftCorner<2, 2>();

                Eigen::Matrix2d P = Q2;
                for(int k = 0; k < 200000; k++)
                {
                    const double s = w.r_current + (B2.transpose() * P * B2)(0, 0);
                    const Eigen::RowVector2d BtPA = B2.transpose() * P * A2;
                    const Eigen::Matrix2d P_next = Q2 + A2.transpose() * P * A2 - BtPA.transpose() * BtPA / s;
                    const double diff = (P_next - P).cwiseAbs().maxCoeff();
                    P = P_next;
                    if(diff < 1e-10 * std::max(1.0, P.cwiseAbs().maxCoeff())) break;
                }
                const double s = w.r_current + (B2.transpose() * P * B2)(0, 0);
                const Eigen::RowVector2d K2 = (B2.transpose() * P * A2) / s;
                return RowVector3d(K2(0), K2(1), 0.0);
            }

            const Matrix3d P = solve_dare(m.A, m.B, Q, w.r_current);
            const double s = w.r_current + (m.B.transpose() * P * m.B)(0, 0);
            return (m.B.transpose() * P * m.A) / s;
        }

        // ------------------------------------------------------------
        // 台形速度プロファイル（目標軌道の生成）
        // ------------------------------------------------------------
        struct ReferencePoint
        {
            double position = 0.0;      // [rad]
            double velocity = 0.0;      // [rad/s]
            double acceleration = 0.0;  // [rad/s²]
        };

        class TrapezoidalProfile
        {
            public:
            /// @param max_velocity 最大速度 [rad/s]（0 以下でステップ目標）
            /// @param max_acceleration 最大加速度 [rad/s²]（0 以下でステップ目標）
            void plan(double start, double goal, double max_velocity, double max_acceleration)
            {
                start_ = start;
                goal_ = goal;
                const double distance = std::abs(goal - start);
                dir_ = (goal >= start) ? 1.0 : -1.0;

                if(max_velocity <= 0.0 || max_acceleration <= 0.0 || distance <= 0.0)
                {
                    step_ = true;
                    t_acc_ = t_flat_ = 0.0;
                    return;
                }

                step_ = false;
                a_ = max_acceleration;
                // 最大速度に到達しない場合は三角形プロファイル
                v_peak_ = std::min(max_velocity, std::sqrt(distance * max_acceleration));
                t_acc_ = v_peak_ / a_;
                const double d_acc = 0.5 * a_ * t_acc_ * t_acc_;
                t_flat_ = (distance - 2.0 * d_acc) / v_peak_;
            }

            double duration() const { return step_ ? 0.0 : 2.0 * t_acc_ + t_flat_; }

            ReferencePoint sample(double t) const
            {
                ReferencePoint r;
                if(step_ || t >= duration())
                {
                    r.position = goal_;
                    return r;
                }
                if(t <= 0.0)
                {
                    r.position = start_;
                    return r;
                }

                double s, v, a;
                if(t < t_acc_)
                {
                    a = a_;
                    v = a_ * t;
                    s = 0.5 * a_ * t * t;
                }
                else if(t < t_acc_ + t_flat_)
                {
                    const double tt = t - t_acc_;
                    a = 0.0;
                    v = v_peak_;
                    s = 0.5 * a_ * t_acc_ * t_acc_ + v_peak_ * tt;
                }
                else
                {
                    const double td = duration() - t;  // 終了までの残り時間
                    a = -a_;
                    v = a_ * td;
                    s = std::abs(goal_ - start_) - 0.5 * a_ * td * td;
                }

                r.position = start_ + dir_ * s;
                r.velocity = dir_ * v;
                r.acceleration = dir_ * a;
                return r;
            }

            private:
            double start_ = 0.0, goal_ = 0.0, dir_ = 1.0;
            double a_ = 0.0, v_peak_ = 0.0, t_acc_ = 0.0, t_flat_ = 0.0;
            bool step_ = true;
        };

        // ------------------------------------------------------------
        // サーボ型 LQR コントローラ
        //   u = u_ff - K [θ - θ_ref, ω - ω_ref, z]
        //   z_{k+1} = z_k + dt (θ - θ_ref)   （飽和時は積分を止めるアンチワインドアップ付き）
        // ------------------------------------------------------------
        class LqrController
        {
            public:
            LqrController(const MotorParams& motor, const LqrWeights& weights, double dt, double max_integral = 1.0)
            : motor_(motor), weights_(weights), dt_(dt), max_integral_(max_integral)
            {
                model_ = discretize(motor_, dt_);
                K_ = compute_gain(model_, weights_);
            }

            /// @brief 1 制御周期分の指令電流を計算する
            /// @param ref 目標（位置・速度・加速度）
            /// @param position 現在位置 [rad]
            /// @param velocity 現在速度 [rad/s]
            /// @return 指令電流 [A]（飽和済み）
            double compute(const ReferencePoint& ref, double position, double velocity)
            {
                const double e_pos = position - ref.position;
                const double e_vel = velocity - ref.velocity;

                // フィードフォワード: 目標軌道を追従するのに必要な電流
                const double u_ff = (motor_.j * ref.acceleration + motor_.b * ref.velocity) / motor_.kt;

                const Vector3d x(e_pos, e_vel, integral_);
                const double u_raw = u_ff - (K_ * x)(0, 0);
                const double u = std::clamp(u_raw, -motor_.i_max, motor_.i_max);

                // 条件付き積分によるアンチワインドアップ
                //   飽和していない、または積分することで飽和が緩和される方向のときだけ積分する
                if(weights_.q_integral > 0.0)
                {
                    const bool saturated = (u_raw != u);
                    const double du_dz = -K_(2);
                    const bool relieves = saturated && ((u_raw > u) == (du_dz * e_pos < 0.0));
                    if(!saturated || relieves)
                    {
                        integral_ += dt_ * e_pos;
                        integral_ = std::clamp(integral_, -max_integral_, max_integral_);
                    }
                }

                return u;
            }

            void reset_integral() { integral_ = 0.0; }
            double integral() const { return integral_; }
            const RowVector3d& gain() const { return K_; }
            const DiscreteModel& model() const { return model_; }
            const MotorParams& motor_params() const { return motor_; }

            private:
            MotorParams motor_;
            LqrWeights weights_;
            double dt_;
            double max_integral_;
            DiscreteModel model_;
            RowVector3d K_;
            double integral_ = 0.0;
        };
    }
}

#endif
