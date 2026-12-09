#ifndef SUBPROBLEM_HPP
#define SUBPROBLEM_HPP

#include "data.hpp"

#include "gurobi_c++.h"
#include <iostream>
#include <stdexcept>
#include <vector>

class Master;

class Subproblem {
    public:
        Subproblem(GRBEnv &env) : subproblem_dual_model(env) { subproblem_dual_model.set(GRB_IntParam_OutputFlag, 0); }

        void build_dual_subproblem(Data &inst, std::vector<int> &x_bar, int scen);
        void update_dual_subproblem(Data &inst, std::vector<int> &x_bar);
        bool solve_subproblem(Data &inst);

        void add_feasibility_cut(Data &inst, int scen, Master &master_problem);
        // void add_optimality_cut(Data &inst, int scen, Master &master_problem); // multicut version

    // private:
        GRBModel subproblem_dual_model;

        std::vector<GRBVar> u, v;
        std::vector<std::vector<GRBConstr>> constraints_y; // dual constraints associated with y_ij (primal varaible)

        // objective value
        double objective_value;
        // dual solution
        std::vector<double> u_bar, v_bar;
        // primal solution                        
        std::vector<std::vector<double>> y_bar;

        // extreme ray
        void get_extreme_rays(Data &inst);
        std::vector<double> u_ray, v_ray; 
};

#endif