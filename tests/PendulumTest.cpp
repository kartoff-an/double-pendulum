#include "Pendulum.hpp"
#include <cassert>
#include <cmath>
#include <stdexcept>

namespace
{
    bool near(double lhs, double rhs, double tolerance = 1e-8)
    {
        return std::abs(lhs - rhs) <= tolerance;
    }

    void testMassScalingDoesNotChangeMotion()
    {
        DoublePendulum standard(1.0, 1.0, 0.5, 0.5, 0.7, -0.3, 0.0, 0.0);
        DoublePendulum lightweight(1e-6, 1e-6, 0.5, 0.5, 0.7, -0.3, 0.0, 0.0);

        for (int i = 0; i < 100; ++i)
        {
            standard.step(0.001);
            lightweight.step(0.001);
        }

        const auto standardBob = standard.getBob2Position();
        const auto lightweightBob = lightweight.getBob2Position();
        assert(near(standardBob.first, lightweightBob.first));
        assert(near(standardBob.second, lightweightBob.second));
    }

    void testInvalidPhysicalParametersAreRejected()
    {
        bool rejected = false;
        try
        {
            DoublePendulum pendulum(1.0, 1.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0);
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        assert(rejected);
    }

    void testInvalidTimeStepIsRejected()
    {
        DoublePendulum pendulum(1.0, 1.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0);
        bool rejected = false;
        try
        {
            pendulum.step(0.0);
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        assert(rejected);
    }
}

int main()
{
    testMassScalingDoesNotChangeMotion();
    testInvalidPhysicalParametersAreRejected();
    testInvalidTimeStepIsRejected();
}
