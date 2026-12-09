#include "subproblem.hpp"
#include "master.hpp"

using namespace std;

void Subproblem::build_dual_subproblem(Data &inst, vector<int> &x_bar, int scen) {

    // initialize variables of the second stage (dual variables from primal subproblem)
    this->u.resize(inst.nCustomers);   // variable associated with constraints demand constraints
    this->v.resize(inst.nFacilities);  // variable associated with constraints capacity constraints
    for (int j = 0; j < inst.nCustomers; j++) {
        this->u[j] = this->subproblem_dual_model.addVar(-GRB_INFINITY, GRB_INFINITY, 0, GRB_CONTINUOUS, "u_" + to_string(j));
    }
    for (int i = 0; i < inst.nFacilities; i++) {
        this->v[i] = this->subproblem_dual_model.addVar(0, GRB_INFINITY, 0, GRB_CONTINUOUS, "v_" + to_string(i));
    }

    // define objective function
    GRBLinExpr obj = 0;
    for (int j = 0; j < inst.nCustomers; j++) {
        obj += inst.lambda[scen][j] * this->u[j];
    }
    for (int i = 0; i < inst.nFacilities; i++) {
        obj -= (inst.s[i] * x_bar[i]) * this->v[i];
    }
    this->subproblem_dual_model.setObjective(obj, GRB_MAXIMIZE);

    // define constraints
    this->constraints_y.resize(inst.nFacilities, std::vector<GRBConstr>(inst.nCustomers));
    for (int i = 0; i < inst.nFacilities; i++) {
        for (int j = 0; j < inst.nCustomers; j++) {
            this->constraints_y[i][j] = this->subproblem_dual_model.addConstr(this->u[j] - this->v[i] <= inst.c[i][j], "constraint_second_stage_f" + to_string(i) + "_" + to_string(j));
        }
    }
}

void Subproblem::update_dual_subproblem(Data &inst, vector<int> &x_bar) {

    // only the objective coefficients of v depend on x_bar
    for (int i = 0; i < inst.nFacilities; i++) {
        this->v[i].set(GRB_DoubleAttr_Obj, -(inst.s[i] * x_bar[i]));
    }
}

bool Subproblem::solve_subproblem(Data &inst) {
    this->subproblem_dual_model.set(GRB_IntParam_InfUnbdInfo, 1);     // enable additional information about infeasibility
    this->subproblem_dual_model.set(GRB_IntParam_DualReductions, 0);  // keeps the status out of INF_OR_UNBD, where no ray exists
    this->subproblem_dual_model.optimize();                           // solve the model

    // verify subproblem solution
    int status = this->subproblem_dual_model.get(GRB_IntAttr_Status);
    if (status == GRB_UNBOUNDED) {
        // dual unbounded = primal subproblem infeasible (feasibility cut)
        return false;
    }
    
    // get objective value
    this->objective_value = this->subproblem_dual_model.get(GRB_DoubleAttr_ObjVal);

    // get dual variables values
    this->u_bar.assign(inst.nCustomers, 0);
    this->v_bar.assign(inst.nFacilities, 0);
    for (int j = 0; j < inst.nCustomers; j++) {
        this->u_bar[j] = this->u[j].get(GRB_DoubleAttr_X);
    }
    for (int i = 0; i < inst.nFacilities; i++) {
        this->v_bar[i] = this->v[i].get(GRB_DoubleAttr_X);
    }
    
    // get primal variables values
    this->y_bar.assign(inst.nFacilities, std::vector<double>(inst.nCustomers, 0));
    for (int i = 0; i < inst.nFacilities; i++) {
        for (int j = 0; j < inst.nCustomers; j++) {
            this->y_bar[i][j] = this->constraints_y[i][j].get(GRB_DoubleAttr_Pi);
        }
    }

    return true;
}

// void Subproblem::add_optimality_cut(Data &inst, int scen, Master &master_problem) {
//     if (!master_problem.z_created[scen]) {
//         master_problem.z[scen] = master_problem.master_model.addVar(-GRB_INFINITY, GRB_INFINITY, inst.prob(scen), GRB_CONTINUOUS, "z_" + to_string(scen));
//         master_problem.z_created[scen] = 1;
//     }

//     // optimality cut: h - Tx <= z
//     GRBLinExpr expr = 0;
//     for (int i = 0; i < inst.nFacilities; i++) {   // -Tx
//         expr -= inst.s[i] * this->v_bar[i] * master_problem.x[i];
//     }
//     for (int j = 0; j < inst.nCustomers; j++) {    // h
//         expr += inst.lambda[scen][j] * this->u_bar[j];
//     }
//     master_problem.master_model.addConstr(expr <= master_problem.z[scen], "optimality_cut_scen_" + to_string(scen));
// }

void Subproblem::add_feasibility_cut(Data &inst, int scen, Master &master_problem) {
    this->get_extreme_rays(inst);

    // feasibility cut: r * (h - Tx) <= 0
    GRBLinExpr expr = 0;
    for (int i = 0; i < inst.nFacilities; i++) {
        expr -= inst.s[i] * this->v_ray[i] * master_problem.x[i];
    }
    for (int j = 0; j < inst.nCustomers; j++) {
        expr += inst.lambda[scen][j] * this->u_ray[j];
    }
    master_problem.master_model.addConstr(expr <= 0, "feasibility_cut_scen_" + to_string(scen));
}

void Subproblem::get_extreme_rays(Data &inst) {
    this->u_ray.assign(inst.nCustomers, 0);
    this->v_ray.assign(inst.nFacilities, 0);
    for (int j = 0; j < inst.nCustomers; j++) {
        this->u_ray[j] = this->u[j].get(GRB_DoubleAttr_UnbdRay);
    }
    for (int i = 0; i < inst.nFacilities; i++) {
        this->v_ray[i] = this->v[i].get(GRB_DoubleAttr_UnbdRay);
    }
}
