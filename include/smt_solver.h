#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <optional>
#include <variant>
#include <functional>

namespace ap {

/**
 * @brief Satisfiability Modulo Theories (SMT) solver for timing constraint verification
 *
 * Provides SMT based constraint solving for formal verification of timing properties
 * and path feasibility analysis. Supports formal proof generation for DO-178C DAL A
 * certification requirements (CR-PT-05, CR-SW-01, DR-FCC-04).
 */
class SMTSolver {
public:
    /**
     * @brief Solver result status
     */
    enum class SolverResult {
        SAT,                // Satisfiable (constraints can be satisfied)
        UNSAT,              // Unsatisfiable (constraints cannot be satisfied)
        UNKNOWN,            // Solver could not determine satisfiability
        TIMEOUT,            // Solver timed out
        ERROR               // Solver error occurred
    };

    /**
     * @brief SMT logic theory
     */
    enum class Logic {
        QF_LIA,             // Quantifier free linear integer arithmetic
        QF_LRA,             // Quantifier free linear real arithmetic
        QF_NIA,             // Quantifier free nonlinear integer arithmetic
        QF_NRA,             // Quantifier free nonlinear real arithmetic
        QF_BV,              // Quantifier free bitvector
        QF_AUFBV,           // Quantifier free arrays, uninterpreted functions, bitvectors
        QF_UFLIA,           // Quantifier free uninterpreted functions with linear integer arithmetic
        ALL                 // All theories
    };

    /**
     * @brief Expression types for SMT formulas
     */
    enum class ExprType {
        BOOLEAN,
        INTEGER,
        REAL,
        BITVECTOR
    };

    /**
     * @brief SMT expression node
     */
    struct Expr {
        std::string id;
        ExprType type;
        std::string operation;
        std::vector<std::string> operands;
        std::variant<bool, int64_t, double, std::string> value;
        size_t bitvector_width = 0;
    };

    /**
     * @brief Variable declaration
     */
    struct Variable {
        std::string name;
        ExprType type;
        size_t bitvector_width = 0;
        std::optional<std::variant<int64_t, double>> lower_bound;
        std::optional<std::variant<int64_t, double>> upper_bound;
    };

    /**
     * @brief Assertion (constraint)
     */
    struct Assertion {
        std::string name;
        std::string formula;
        bool is_assumption = false;
    };

    /**
     * @brief Model (satisfying assignment)
     */
    struct Model {
        std::map<std::string, std::variant<bool, int64_t, double, std::string>> assignments;
        bool is_valid = false;
    };

    /**
     * @brief Proof trace for unsatisfiable results
     */
    struct ProofTrace {
        std::vector<std::string> core_assertions;
        std::string proof_text;
        bool has_proof = false;
    };

    /**
     * @brief Solver result with details
     */
    struct Result {
        SolverResult status;
        Model model;
        ProofTrace proof;
        double solve_time_seconds;
        std::string solver_message;
    };

    /**
     * @brief Solver configuration
     */
    struct SolverConfig {
        Logic logic = Logic::QF_LRA;
        double timeout_seconds = 60.0;
        bool produce_models = true;
        bool produce_proofs = false;
        bool produce_unsat_cores = true;
        bool incremental_mode = true;
        int random_seed = 0;
        bool verbose = false;
    };

public:
    SMTSolver();
    ~SMTSolver();

    /**
     * @brief Configure solver parameters
     */
    void configure(const SolverConfig& config);

    /**
     * @brief Set the logic theory to use
     */
    void setLogic(Logic logic);

    /**
     * @brief Declare a variable
     */
    void declareVariable(const Variable& var);

    /**
     * @brief Declare an integer variable
     */
    void declareInt(const std::string& name);

    /**
     * @brief Declare a real variable
     */
    void declareReal(const std::string& name);

    /**
     * @brief Declare a boolean variable
     */
    void declareBool(const std::string& name);

    /**
     * @brief Declare a bitvector variable
     */
    void declareBitVector(const std::string& name, size_t width);

    /**
     * @brief Add an assertion (constraint)
     */
    void assertFormula(const std::string& formula);

    /**
     * @brief Add a named assertion
     */
    void assertFormula(const std::string& name, const std::string& formula);

    /**
     * @brief Add an assumption (soft constraint)
     */
    void assume(const std::string& formula);

    /**
     * @brief Create an integer constant expression
     */
    static std::string intConst(int64_t value);

    /**
     * @brief Create a real constant expression
     */
    static std::string realConst(double value);

    /**
     * @brief Create a boolean constant expression
     */
    static std::string boolConst(bool value);

    /**
     * @brief Create an equality expression
     */
    static std::string eq(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a less than expression
     */
    static std::string lt(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a less than or equal expression
     */
    static std::string le(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a greater than expression
     */
    static std::string gt(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a greater than or equal expression
     */
    static std::string ge(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create an addition expression
     */
    static std::string add(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a subtraction expression
     */
    static std::string sub(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a multiplication expression
     */
    static std::string mul(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a division expression
     */
    static std::string div(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a logical AND expression
     */
    static std::string land(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a logical AND expression with multiple operands
     */
    static std::string land(const std::vector<std::string>& operands);

    /**
     * @brief Create a logical OR expression
     */
    static std::string lor(const std::string& lhs, const std::string& rhs);

    /**
     * @brief Create a logical OR expression with multiple operands
     */
    static std::string lor(const std::vector<std::string>& operands);

    /**
     * @brief Create a logical NOT expression
     */
    static std::string lnot(const std::string& operand);

    /**
     * @brief Create an implication expression
     */
    static std::string implies(const std::string& antecedent, const std::string& consequent);

    /**
     * @brief Create an if then else expression
     */
    static std::string ite(const std::string& condition,
                           const std::string& then_expr,
                           const std::string& else_expr);

    /**
     * @brief Check satisfiability
     */
    Result checkSat();

    /**
     * @brief Check satisfiability with assumptions
     */
    Result checkSatAssuming(const std::vector<std::string>& assumptions);

    /**
     * @brief Get the model (satisfying assignment) if SAT
     */
    Model getModel() const;

    /**
     * @brief Get unsatisfiable core if UNSAT
     */
    std::vector<std::string> getUnsatCore() const;

    /**
     * @brief Get proof if UNSAT and proofs enabled
     */
    ProofTrace getProof() const;

    /**
     * @brief Push a new assertion scope
     */
    void push();

    /**
     * @brief Pop an assertion scope
     */
    void pop();

    /**
     * @brief Reset all assertions
     */
    void reset();

    /**
     * @brief Get solver name and version
     */
    std::string getSolverInfo() const;

    /**
     * @brief Export assertions to SMT-LIB2 format
     */
    std::string exportToSMTLIB2() const;

    /**
     * @brief Get number of declared variables
     */
    size_t getVariableCount() const;

    /**
     * @brief Get number of assertions
     */
    size_t getAssertionCount() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * @brief Timing constraint solver for WCET verification
 *
 * Specialized SMT based solver for timing constraint verification
 */
class TimingConstraintSolver {
public:
    /**
     * @brief Timing constraint types
     */
    enum class ConstraintType {
        EXECUTION_BOUND,        // wcet(f) <= bound
        RESPONSE_TIME_BOUND,    // response_time(task) <= deadline
        LATENCY_BOUND,          // latency(input, output) <= bound
        JITTER_BOUND,           // jitter(signal) <= bound
        PERIOD_CONSTRAINT,      // period(task) = value
        PRECEDENCE              // task1 finishes before task2 starts
    };

    /**
     * @brief Timing constraint definition
     */
    struct TimingConstraint {
        std::string id;
        ConstraintType type;
        std::string subject;            // Task/function/signal name
        double bound_ns;                // Time bound in nanoseconds
        std::string condition;          // Optional condition
        bool is_hard_constraint = true;
    };

    /**
     * @brief Task timing model
     */
    struct TaskModel {
        std::string name;
        double wcet_ns;
        double bcet_ns;
        double period_ns;
        double deadline_ns;
        int priority;
        std::vector<std::string> predecessors;
        std::vector<std::string> successors;
    };

    /**
     * @brief Verification result
     */
    struct VerificationResult {
        bool all_constraints_satisfied;
        std::map<std::string, bool> constraint_status;
        std::vector<std::string> violated_constraints;
        std::map<std::string, double> computed_bounds;
        std::string proof_certificate;
        double verification_time_seconds;
    };

public:
    TimingConstraintSolver();
    ~TimingConstraintSolver();

    /**
     * @brief Add a timing constraint
     */
    void addConstraint(const TimingConstraint& constraint);

    /**
     * @brief Add a task model
     */
    void addTaskModel(const TaskModel& task);

    /**
     * @brief Set the system period (for periodic systems)
     */
    void setSystemPeriod(double period_ns);

    /**
     * @brief Verify all timing constraints
     */
    VerificationResult verify();

    /**
     * @brief Check if a specific constraint is satisfiable
     */
    bool checkConstraint(const std::string& constraint_id);

    /**
     * @brief Compute response time bounds for all tasks
     */
    std::map<std::string, double> computeResponseTimeBounds();

    /**
     * @brief Generate formal proof certificate
     */
    std::string generateProofCertificate() const;

    /**
     * @brief Clear all constraints and models
     */
    void clear();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace ap
