#ifndef DATA_HPP
#define DATA_HPP

#include <iosfwd>
#include <string>
#include <vector>

class Data {
public:
    Data();

    // Reads the instance. Throws std::runtime_error if the file cannot be
    // opened, ends earlier than expected or holds inconsistent data.
    void read(const std::string& file);

    // ---------------------------------------------------------------- data
    std::string name;                        // file name (without directory)

    int nFacilities;                         // |I|
    int nCustomers;                          // |J|
    int nScenarios;                          // |Omega|

    std::vector<double> s;                   // capacity s_i               [m]
    std::vector<double> f;                   // fixed cost f_i             [m]
    std::vector<double> p;                   // probability p^w            [S]
    std::vector<std::vector<double> > c;        // unit cost c[i][j]    [m][n]
    std::vector<std::vector<double> > lambda;   // demand lambda[w][j]  [S][n]

    // -------------------------------------------------------- derived data
    double totalCapacity;                    // sum_i s_i
    std::vector<double> scenDemand;          // sum_j lambda_j^w           [S]
    std::vector<double> meanDemand;          // E[lambda_j]                [n]

    // ----------------------------------------------------------- accessors
    int    numFacilities()  const { return nFacilities; }
    int    numCustomers()   const { return nCustomers; }
    int    numScenarios()   const { return nScenarios; }

    double capacity(int i)        const { return s[i]; }           // s_i
    double fixedCost(int i)       const { return f[i]; }           // f_i
    double unitCost(int i, int j) const { return c[i][j]; }        // c_ij
    double prob(int w)            const { return p[w]; }           // p^w
    double demand(int w, int j)   const { return lambda[w][j]; }   // lambda_j^w

    double capacityTotal()        const { return totalCapacity; }  // sum_i s_i
    double scenarioDemand(int w)  const { return scenDemand[w]; }  // sum_j lambda_j^w
    double expectedDemand(int j)  const { return meanDemand[j]; }  // E[lambda_j]
    double maxScenarioDemand()    const;                           // max_w sum_j lambda_j^w

    // sum_i s_i / max_w sum_j lambda_j^w -- the R in the file name.
    double capacityRatio() const;

    // With (16d) in the master the recourse is always feasible; without it,
    // this tells whether opening EVERYTHING at least covers every scenario
    // (if false, the instance itself is infeasible, not just the recourse).
    bool hasRelativelyCompleteRecourse() const;

    // Scales every capacity -- tightens or loosens the instance's R, to
    // measure how the capacity slack affects the feasibility cuts.
    void scaleCapacities(double factor);

    // Consistency check (already called by read()).
    void validate() const;                   // throws std::runtime_error

    // summary() prints about a dozen lines; dump() prints all the data.
    void summary(std::ostream& os) const;
    void dump(std::ostream& os) const;

private:
    void computeDerived();
};

#endif // DATA_HPP
