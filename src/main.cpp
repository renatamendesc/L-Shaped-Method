#include "data.hpp"
#include "master.hpp"
#include "subproblem.hpp"

#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <limits>
#include <chrono>

using namespace std;

int main (int argc, char* argv[])
{
    if (argc < 2) {
        cerr << "usage: " << argv[0] << " instances/<instance.txr>" << endl;
        return 1;
    }
    string path = argv[1];
    Data inst;
    try {
        inst.read(path);
    } catch (const exception& e) {
        cerr << "could not read '" << path << "': " << e.what() << endl;
        return 1;
    }

    auto start = chrono::steady_clock::now();

    const double eps = 1e-6;
    const double time_limit = 3600;
    double lower_bound = -numeric_limits<double>::infinity();
    double upper_bound = numeric_limits<double>::infinity();

    // single gurobi environment shared by all models
    GRBEnv env(true);
    env.set(GRB_IntParam_OutputFlag, 0);
    env.start();

    // build and solve master problem
    Master master(env);
    master.build_master_problem(inst);

    // build a subproblem for each scenario (only the objective changes between iterations)
    vector<int> x_zero(inst.nFacilities, 0);
    vector<Subproblem> subproblems;
    subproblems.reserve(inst.nScenarios);
    for (int w = 0; w < inst.nScenarios; w++) {
        subproblems.emplace_back(env);
        subproblems[w].build_dual_subproblem(inst, x_zero, w);
    }

    while (true) {
        master.solve_master_problem(inst);

        if (master.z_created) {
            lower_bound = master.objective_value;
            if (upper_bound - lower_bound < eps) break;
        }

        // stop if the time limit was reached
        if (chrono::duration<double>(chrono::steady_clock::now() - start).count() > time_limit) {
            break;
        }

        // update and solve the subproblem of each scenario
        bool all_feasible = true;
        for (int w = 0; w < subproblems.size(); w++) {
            subproblems[w].update_dual_subproblem(inst, master.x_bar);
            bool solved = subproblems[w].solve_subproblem(inst);
            if (!solved) {
                // cout << "Add feasibility cut!" << endl;
                subproblems[w].add_feasibility_cut(inst, w, master);
                all_feasible = false;
            }
        }

        // verify if all scenarios were feasible
        if (all_feasible) {
            master.add_single_optimality_cut(inst, subproblems); // one cut per iteration
            double sol = master.calculate_objective_with_subproblems(inst, subproblems);
            if (sol < upper_bound - eps) {
                upper_bound = sol; // update upper bound
            }
        }
    }

    double time = chrono::duration<double>(chrono::steady_clock::now() - start).count();
    double gap = 100 * (upper_bound - lower_bound) / lower_bound;
    if (gap < 0) {
        gap = 0; // the stopping test accepts upper_bound - lower_bound < eps
    }
    cout << endl << "Solution: " << upper_bound << endl;
    cout << "Lower bound: " << lower_bound << endl;
    cout << "Gap: " << gap << "%" << endl;
    cout << "Time: " << time << "s" << endl;
}
