#ifndef MASTER_HPP
#define MASTER_HPP

#include "data.hpp"
#include "subproblem.hpp"

#include "gurobi_c++.h"
#include <iostream>
#include <vector>

class Master {
    public:
        Master(GRBEnv &env) : master_model(env) { master_model.set(GRB_IntParam_OutputFlag, 0); }

        void build_master_problem(Data &inst);
        void solve_master_problem(Data &inst);
        double calculate_objective_with_subproblems(Data &inst, std::vector<Subproblem> &subproblems);
        void add_single_optimality_cut(Data &inst, std::vector<Subproblem> &subproblems);

    // private:
        GRBModel master_model;

        // std::vector<GRBVar> z; // multicut version
        // std::vector<bool> z_created;
        GRBVar z;
        bool z_created = false;

        std::vector<GRBVar> x;
        std::vector<int> x_bar;
        double objective_value;
};

#endif