#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>
#include <AC_PID/AC_PID_2D.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static const float dt_s = 0.0025f;
static const float d_gain = 0.25f;
static const Vector2f no_limit;

// D gain only and no filters, so that the output is the D term
class PID2D : public AC_PID_2D {
public:
    PID2D() : AC_PID_2D(0, 0, d_gain, 0, 0, 0, 0) {}
};

// a step of the target reaches the derivative on error but not the derivative on measurement
TEST(AC_PID_2D, TargetStep)
{
    const Vector2f step{0.1f, -0.2f};
    for (const bool on_measurement : {false, true}) {
        PID2D pid;
        pid.update_all(Vector2f{}, Vector2f{}, dt_s, no_limit, on_measurement);
        const Vector2f out = pid.update_all(step, Vector2f{}, dt_s, no_limit, on_measurement);
        EXPECT_NEAR(out.x, on_measurement ? 0 : step.x / dt_s * d_gain, 1e-3);
        EXPECT_NEAR(out.y, on_measurement ? 0 : step.y / dt_s * d_gain, 1e-3);
    }
}

// both oppose an acceleration of the vehicle alike when the target does not move
TEST(AC_PID_2D, Acceleration)
{
    const Vector2f accel{2.0f, -3.0f};
    for (const bool on_measurement : {false, true}) {
        PID2D pid;
        Vector2f out;
        for (uint8_t i = 0; i < 10; i++) {
            out = pid.update_all(Vector2f{}, accel * (dt_s * i), dt_s, no_limit, on_measurement);
        }
        EXPECT_NEAR(out.x, -accel.x * d_gain, 1e-3);
        EXPECT_NEAR(out.y, -accel.y * d_gain, 1e-3);
    }
}

// a held derivative does not see a step of the measurement, neither then nor afterwards
TEST(AC_PID_2D, HoldDerivative)
{
    const Vector2f accel{2.0f, -3.0f};
    const Vector2f reset{5.0f, 5.0f};
    PID2D pid;
    for (uint8_t i = 0; i < 20; i++) {
        Vector2f velocity = accel * (dt_s * i);
        if (i >= 10) {
            velocity += reset;
        }
        if (i == 10) {
            pid.hold_derivative();
        }
        const Vector2f out = pid.update_all(Vector2f{}, velocity, dt_s, no_limit, true);
        if (i > 0) {
            EXPECT_NEAR(out.x, -accel.x * d_gain, 1e-2);
            EXPECT_NEAR(out.y, -accel.y * d_gain, 1e-2);
        }
    }
}

// the D input can be changed in flight, both ways, without a transient
TEST(AC_PID_2D, ChangeInput)
{
    const Vector2f accel{2.0f, -3.0f};
    for (const bool on_measurement : {false, true}) {
        PID2D pid;
        for (uint8_t i = 0; i < 20; i++) {
            const Vector2f out = pid.update_all(Vector2f{}, accel * (dt_s * i), dt_s, no_limit, (i >= 10) == on_measurement);
            if (i > 0) {
                EXPECT_NEAR(out.x, -accel.x * d_gain, 1e-3);
                EXPECT_NEAR(out.y, -accel.y * d_gain, 1e-3);
            }
        }
    }
}

// a filter reset zeroes the derivative and restarts it from the measurement at the reset
TEST(AC_PID_2D, ResetFilter)
{
    const Vector2f accel{2.0f, -3.0f};
    const Vector2f start{5.0f, 5.0f};
    PID2D pid;
    pid.update_all(Vector2f{}, Vector2f{}, dt_s, no_limit, true);
    pid.reset_filter();
    for (uint8_t i = 0; i < 10; i++) {
        const Vector2f out = pid.update_all(Vector2f{}, start + accel * (dt_s * i), dt_s, no_limit, true);
        EXPECT_NEAR(out.x, i == 0 ? 0 : -accel.x * d_gain, 1e-2);
        EXPECT_NEAR(out.y, i == 0 ? 0 : -accel.y * d_gain, 1e-2);
    }
}

// the derivative on measurement does not step after updates with an invalid measurement
TEST(AC_PID_2D, InvalidMeasurement)
{
    const Vector2f accel{2.0f, -3.0f};
    PID2D pid;
    for (uint8_t i = 0; i < 40; i++) {
        const bool invalid = i >= 10 && i < 30;
        const Vector2f out = pid.update_all(Vector2f{}, invalid ? Vector2f{NAN, NAN} : accel * (dt_s * i), dt_s, no_limit, true);
        if (invalid) {
            EXPECT_TRUE(out.is_zero());
        } else if (i > 0) {
            EXPECT_NEAR(out.x, -accel.x * d_gain, 1e-3);
            EXPECT_NEAR(out.y, -accel.y * d_gain, 1e-3);
        }
    }
}

// the derivative on measurement keeps the change seen during an update with zero dt
TEST(AC_PID_2D, ZeroDt)
{
    const Vector2f accel{2.0f, -3.0f};
    PID2D pid;
    for (uint8_t i = 0; i < 10; i++) {
        const Vector2f out = pid.update_all(Vector2f{}, accel * (dt_s * i), dt_s, no_limit, true);
        if (i > 0) {
            EXPECT_NEAR(out.x, -accel.x * d_gain, 1e-3);
            EXPECT_NEAR(out.y, -accel.y * d_gain, 1e-3);
        }
        pid.update_all(Vector2f{}, accel * (dt_s * (i + 0.5f)), 0, no_limit, true);
    }
}

AP_GTEST_MAIN()
