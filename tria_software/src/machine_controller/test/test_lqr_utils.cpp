#include <gtest/gtest.h>

#include <cmath>

#include "machine_controller/lqr_utils.hpp"

using namespace machine_controller::lqr;

namespace
{
    constexpr double GEAR = 36.0;
    constexpr double DT = 0.001;

    // 実機に近いシミュレーション（クーロン摩擦・外乱・センサ量子化あり）
    struct Plant
    {
        MotorParams p;
        double coulomb = 0.02;
        double load = 0.0;
        double theta = 0.0;
        double omega = 0.0;

        void step(double i, double dt)
        {
            const int sub = 10;
            for(int k = 0; k < sub; k++)
            {
                const double tau = p.kt * i - p.b * omega - coulomb * std::tanh(omega / 0.05) - load;
                omega += dt / sub * tau / p.j;
                theta += dt / sub * omega;
            }
        }

        // MCU から届く値と同じ分解能に量子化する
        double measured_position() const
        {
            const double rev = theta * GEAR / (2.0 * M_PI);
            return std::round(rev * 100.0) / 100.0 * 2.0 * M_PI / GEAR;
        }
        double measured_velocity() const
        {
            const double rpm = std::round(omega * GEAR * 60.0 / (2.0 * M_PI));
            return rpm * 2.0 * M_PI / 60.0 / GEAR;
        }
    };

    struct SimResult
    {
        double final_error;
        double max_overshoot;
        double max_current;
    };

    SimResult simulate(double goal, double load, double duration, double vmax = 300.0 * 2.0 * M_PI / 60.0, double amax = 100.0)
    {
        MotorParams mp;
        LqrController ctrl(mp, LqrWeights(), DT);
        Plant plant;
        plant.load = load;

        TrapezoidalProfile prof;
        prof.plan(0.0, goal, vmax, amax);

        SimResult r{0.0, 0.0, 0.0};
        const int steps = static_cast<int>(duration / DT);
        for(int k = 0; k < steps; k++)
        {
            const auto ref = prof.sample(k * DT);
            const double i = ctrl.compute(ref, plant.measured_position(), plant.measured_velocity());
            r.max_current = std::max(r.max_current, std::abs(i));
            plant.step(i, DT);
            r.max_overshoot = std::max(r.max_overshoot, (plant.theta - goal) * (goal >= 0 ? 1.0 : -1.0));
        }
        r.final_error = plant.theta - goal;
        return r;
    }
}

TEST(LqrUtils, DareSolutionSatisfiesRiccati)
{
    const auto m = discretize(MotorParams(), DT);
    Matrix3d Q = Matrix3d::Zero();
    Q.diagonal() << 100.0, 1.0, 100.0;
    const double R = 1.0;
    const auto P = solve_dare(m.A, m.B, Q, R);

    const double s = R + (m.B.transpose() * P * m.B)(0, 0);
    const RowVector3d BtPA = m.B.transpose() * P * m.A;
    const Matrix3d residual = Q + m.A.transpose() * P * m.A - BtPA.transpose() * BtPA / s - P;
    EXPECT_LT(residual.cwiseAbs().maxCoeff(), 1e-6 * P.cwiseAbs().maxCoeff());
}

TEST(LqrUtils, ClosedLoopIsStable)
{
    const auto m = discretize(MotorParams(), DT);
    const auto K = compute_gain(m, LqrWeights());
    const Matrix3d Acl = m.A - m.B * K;
    const auto eig = Acl.eigenvalues();
    for(int i = 0; i < 3; i++)
    {
        EXPECT_LT(std::abs(eig(i)), 1.0);
    }
    // 位置・速度ゲインは正（負帰還）
    EXPECT_GT(K(0), 0.0);
    EXPECT_GT(K(1), 0.0);
}

TEST(LqrUtils, ZohMatchesFineEuler)
{
    // 離散化モデルが細かいオイラー積分と一致することを確認
    MotorParams p;
    const auto m = discretize(p, DT);
    double th = 0.0, w = 0.5;
    const double i = 2.0;
    for(int k = 0; k < 10000; k++)
    {
        w += DT / 10000 * (p.kt * i - p.b * w) / p.j;
        th += DT / 10000 * w;
    }
    const Vector3d x = m.A * Vector3d(0.0, 0.5, 0.0) + m.B * i;
    EXPECT_NEAR(x(0), th, 1e-8);
    EXPECT_NEAR(x(1), w, 1e-6);
}

TEST(LqrUtils, TrapezoidalProfileReachesGoal)
{
    TrapezoidalProfile prof;
    prof.plan(1.0, -4.0, 2.0, 5.0);
    const auto end = prof.sample(prof.duration());
    EXPECT_DOUBLE_EQ(end.position, -4.0);
    EXPECT_DOUBLE_EQ(end.velocity, 0.0);
    // 中間で速度が最大速度を超えない
    for(double t = 0.0; t < prof.duration(); t += 0.01)
    {
        EXPECT_LE(std::abs(prof.sample(t).velocity), 2.0 + 1e-9);
    }
    // 位置が連続
    const double tm = prof.duration() / 2.0;
    EXPECT_NEAR(prof.sample(tm).position, prof.sample(tm + 1e-6).position, 1e-4);
}

TEST(LqrSimulation, PositionStep)
{
    // ロータ 50 回転 = 出力軸 50/36 回転
    const double goal = 50.0 * 2.0 * M_PI / GEAR;
    const auto r = simulate(goal, 0.0, 3.0);
    // 誤差がロータ 0.5 回転以内
    EXPECT_LT(std::abs(r.final_error) * GEAR / (2.0 * M_PI), 0.5);
    EXPECT_LT(r.max_overshoot * GEAR / (2.0 * M_PI), 2.0);
    EXPECT_LE(r.max_current, MotorParams().i_max + 1e-9);
}

TEST(LqrSimulation, RejectsConstantLoad)
{
    // 一定外乱（重力など）0.3N·m があっても積分で定常偏差がなくなる
    const double goal = -30.0 * 2.0 * M_PI / GEAR;
    const auto r = simulate(goal, 0.3, 5.0);
    EXPECT_LT(std::abs(r.final_error) * GEAR / (2.0 * M_PI), 0.5);
}

TEST(LqrSimulation, StepWithoutProfileSaturatesSafely)
{
    // 軌道生成なし（ステップ目標）でも発散せず収束する
    const double goal = 100.0 * 2.0 * M_PI / GEAR;
    const auto r = simulate(goal, 0.0, 5.0, 0.0, 0.0);
    EXPECT_LT(std::abs(r.final_error) * GEAR / (2.0 * M_PI), 0.5);
    EXPECT_LE(r.max_current, MotorParams().i_max + 1e-9);
}
