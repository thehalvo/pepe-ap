#include "execution_budget.h"
#include <gtest/gtest.h>
#include <chrono>

namespace ap {
namespace test {

TEST(ExecutionBudgetTest, AllowsWorkBeforeDeadline) {
    using namespace std::chrono;
    const auto start = ExecutionBudget::TimePoint{};
    ExecutionBudget budget(duration_cast<ExecutionBudget::Duration>(milliseconds(20)), start);

    EXPECT_TRUE(budget.checkpoint(start + duration_cast<ExecutionBudget::Duration>(milliseconds(19))));
    EXPECT_TRUE(budget.permitsActuatorCommit(
        start + duration_cast<ExecutionBudget::Duration>(milliseconds(19))));
    EXPECT_FALSE(budget.expired(start + duration_cast<ExecutionBudget::Duration>(milliseconds(19))));
}

TEST(ExecutionBudgetTest, RejectsWorkAtAndAfterDeadline) {
    using namespace std::chrono;
    const auto start = ExecutionBudget::TimePoint{};
    const auto budget_duration = duration_cast<ExecutionBudget::Duration>(milliseconds(20));
    ExecutionBudget budget(budget_duration, start);
    const auto deadline = start + budget_duration;

    EXPECT_FALSE(budget.permitsActuatorCommit(deadline));
    EXPECT_FALSE(budget.checkpoint(deadline + duration_cast<ExecutionBudget::Duration>(milliseconds(1))));
    EXPECT_EQ(budget.overrun(deadline + duration_cast<ExecutionBudget::Duration>(milliseconds(3))),
              duration_cast<ExecutionBudget::Duration>(milliseconds(3)));
    EXPECT_FALSE(budget.checkpoint(deadline - duration_cast<ExecutionBudget::Duration>(milliseconds(1))));
}

TEST(ExecutionBudgetTest, RejectsNonPositiveBudgetImmediately) {
    const auto start = ExecutionBudget::TimePoint{};
    ExecutionBudget budget(ExecutionBudget::Duration::zero(), start);

    EXPECT_FALSE(budget.checkpoint(start));
    EXPECT_FALSE(budget.permitsActuatorCommit(start));
}

}
}
