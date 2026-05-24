#pragma once

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <optional>
#include <functional>

namespace ap {

/**
 * @brief Integer Linear Programming solver for WCET path analysis
 *
 * Provides ILP formulation and solving capabilities for worst case execution time
 * analysis using the Implicit Path Enumeration Technique (IPET). This supports
 * formal WCET proof generation per DO-178C DAL A requirements (CR-PT-05, DR-FCC-04).
 */
class ILPSolver {
public:
    /**
     * @brief Solver status codes
     */
    enum class SolverStatus {
        OPTIMAL,            // Optimal solution found
        FEASIBLE,           // Feasible solution found (may not be optimal)
        INFEASIBLE,         // Problem is infeasible
        UNBOUNDED,          // Problem is unbounded
        TIMEOUT,            // Solver timed out
        ERROR,              // Solver error occurred
        NOT_SOLVED          // Problem has not been solved yet
    };

    /**
     * @brief Variable type for ILP formulation
     */
    enum class VariableType {
        CONTINUOUS,         // Continuous variable
        INTEGER,            // Integer variable
        BINARY              // Binary (0/1) variable
    };

    /**
     * @brief Constraint sense
     */
    enum class ConstraintSense {
        LESS_EQUAL,         // <=
        EQUAL,              // =
        GREATER_EQUAL       // >=
    };

    /**
     * @brief Optimization direction
     */
    enum class OptimizationDirection {
        MAXIMIZE,           // Maximize objective
        MINIMIZE            // Minimize objective
    };

    /**
     * @brief Variable definition
     */
    struct Variable {
        std::string name;
        VariableType type;
        double lower_bound;
        double upper_bound;
        double objective_coefficient;
    };

    /**
     * @brief Linear constraint definition
     */
    struct Constraint {
        std::string name;
        std::map<std::string, double> coefficients;
        ConstraintSense sense;
        double rhs;
    };

    /**
     * @brief ILP problem definition
     */
    struct Problem {
        std::string name;
        OptimizationDirection direction;
        std::vector<Variable> variables;
        std::vector<Constraint> constraints;
    };

    /**
     * @brief Solution result
     */
    struct Solution {
        SolverStatus status;
        double objective_value;
        std::map<std::string, double> variable_values;
        double solve_time_seconds;
        size_t iterations;
        size_t nodes_explored;
        std::string solver_message;
    };

    /**
     * @brief Solver configuration
     */
    struct SolverConfig {
        double timeout_seconds = 300.0;
        double relative_gap_tolerance = 1e-6;
        double absolute_gap_tolerance = 1e-9;
        size_t max_iterations = 1000000;
        size_t max_nodes = 1000000;
        bool use_presolve = true;
        bool use_cuts = true;
        int thread_count = 1;
        bool verbose = false;
    };

public:
    ILPSolver();
    ~ILPSolver();

    /**
     * @brief Configure solver parameters
     */
    void configure(const SolverConfig& config);

    /**
     * @brief Create a new problem
     */
    void createProblem(const std::string& name, OptimizationDirection direction);

    /**
     * @brief Add a variable to the problem
     */
    void addVariable(const Variable& var);

    /**
     * @brief Add a variable with default bounds
     */
    void addVariable(const std::string& name, VariableType type,
                     double objective_coeff, double lower = 0.0,
                     double upper = std::numeric_limits<double>::infinity());

    /**
     * @brief Add a constraint to the problem
     */
    void addConstraint(const Constraint& constraint);

    /**
     * @brief Add a constraint with coefficient map
     */
    void addConstraint(const std::string& name,
                       const std::map<std::string, double>& coefficients,
                       ConstraintSense sense, double rhs);

    /**
     * @brief Set the objective function coefficients
     */
    void setObjective(const std::map<std::string, double>& coefficients);

    /**
     * @brief Solve the problem
     */
    Solution solve();

    /**
     * @brief Solve with callback for progress reporting
     */
    Solution solve(std::function<bool(double, double, size_t)> callback);

    /**
     * @brief Get the current problem
     */
    Problem getProblem() const;

    /**
     * @brief Clear the current problem
     */
    void clear();

    /**
     * @brief Check if problem has been created
     */
    bool hasProblem() const;

    /**
     * @brief Get solver name and version
     */
    std::string getSolverInfo() const;

    /**
     * @brief Export problem to LP format string
     */
    std::string exportToLPFormat() const;

    /**
     * @brief Export problem to MPS format string
     */
    std::string exportToMPSFormat() const;

    /**
     * @brief Get variable count
     */
    size_t getVariableCount() const;

    /**
     * @brief Get constraint count
     */
    size_t getConstraintCount() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * @brief WCET specific ILP formulation helper
 *
 * Provides utilities for creating IPET based WCET analysis problems
 */
class WCETILPFormulator {
public:
    /**
     * @brief Basic block execution count variable
     */
    struct BlockVariable {
        std::string block_id;
        std::string variable_name;
        double execution_time_ns;
        bool is_entry;
        bool is_exit;
    };

    /**
     * @brief Flow conservation constraint for CFG edges
     */
    struct FlowConstraint {
        std::string name;
        std::string source_block;
        std::vector<std::string> successor_blocks;
    };

    /**
     * @brief Loop bound constraint
     */
    struct LoopBoundConstraint {
        std::string loop_header;
        std::string loop_body;
        int max_iterations;
    };

public:
    WCETILPFormulator();
    ~WCETILPFormulator();

    /**
     * @brief Add a basic block to the formulation
     */
    void addBlock(const BlockVariable& block);

    /**
     * @brief Add flow conservation constraint
     */
    void addFlowConstraint(const FlowConstraint& constraint);

    /**
     * @brief Add loop bound constraint
     */
    void addLoopBound(const LoopBoundConstraint& bound);

    /**
     * @brief Add infeasible path constraint
     */
    void addInfeasiblePath(const std::vector<std::string>& path);

    /**
     * @brief Generate the ILP problem for WCET
     */
    ILPSolver::Problem generateProblem(const std::string& function_name);

    /**
     * @brief Extract WCET from solution
     */
    double extractWCET(const ILPSolver::Solution& solution) const;

    /**
     * @brief Extract worst case path from solution
     */
    std::vector<std::string> extractWorstCasePath(
        const ILPSolver::Solution& solution) const;

    /**
     * @brief Clear the formulation
     */
    void clear();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace ap
