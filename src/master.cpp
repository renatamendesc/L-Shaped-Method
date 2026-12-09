#include "master.hpp"

using namespace std;

void Master::build_master_problem(Data &inst) {

    // initialize variables of the first stage
    this->x.resize(inst.nFacilities);
    for (int i = 0; i < inst.nFacilities; i++) {
        this->x[i] = this->master_model.addVar(0, 1, 0, GRB_BINARY, "x_" + to_string(i));
    }

    // define objective function
    GRBLinExpr obj = 0;
    for (int i = 0; i < inst.nFacilities; i++) {
        obj += inst.f[i] * this->x[i];
    }
    this->master_model.setObjective(obj, GRB_MINIMIZE);
}

void Master::solve_master_problem(Data &inst) {
    this->master_model.optimize();
    this->x_bar.assign(inst.nFacilities, 0);

    // verify master problem solution
    if (this->master_model.get(GRB_IntAttr_SolCount) > 0) {
        this->objective_value = this->master_model.get(GRB_DoubleAttr_ObjVal);
        for (int i = 0; i < inst.nFacilities; i++) {
            if (this->x[i].get(GRB_DoubleAttr_X) > 0.5) {
                this->x_bar[i] = 1;
            } else {
                this->x_bar[i] = 0;
            }
        }
    } else {
        cout << "No solution found!" << endl;
    }
}

double Master::calculate_objective_with_subproblems(Data &inst, vector<Subproblem> &subproblems) {
    double total = 0;
    for (int i = 0; i < inst.nFacilities; i++) {
        total += inst.f[i] * this->x_bar[i];
    }
    for (int w = 0; w < inst.nScenarios; w++) {
        total += inst.p[w] * subproblems[w].objective_value;
    }
    return total;
}

void Master::add_single_optimality_cut(Data &inst, vector<Subproblem> &subproblems) {
    if (!this->z_created) {
        this->z = this->master_model.addVar(-GRB_INFINITY, GRB_INFINITY, 1.0, GRB_CONTINUOUS, "z");
        this->z_created = true;
    }

    double constant = 0;
    vector<double> coef(inst.nFacilities, 0);
    for (int w = 0; w < inst.nScenarios; w++) {     // optimality cut: h - Tx <= z
        double pw = inst.prob(w);
        for (int j = 0; j < inst.nCustomers; j++) { // h
            constant += pw * inst.lambda[w][j] * subproblems[w].u_bar[j];
        }
        for (int i = 0; i < inst.nFacilities; i++) { // -Tx
            coef[i] -= pw * inst.s[i] * subproblems[w].v_bar[i];
        }
    }

    GRBLinExpr expr = constant;
    for (int i = 0; i < inst.nFacilities; i++) {
        expr += coef[i] * this->x[i];
    }
    this->master_model.addConstr(expr <= this->z, "optimality_cut");
}