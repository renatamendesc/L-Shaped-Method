#include "data.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <ios>
#include <limits>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void fail(const std::string& file, const std::string& msg)
{
    throw std::runtime_error(file + ": " + msg);
}

std::string num(double v)
{
    std::ostringstream os;
    os << v;
    return os.str();
}

std::string baseName(const std::string& path)
{
    const std::size_t pos = path.find_last_of("/\\");
    return pos == std::string::npos ? path : path.substr(pos + 1);
}

class Tokens {
public:
    Tokens(const std::string& path, const std::string& file)
        : in(path.c_str()), fileName(file)
    {
        if (!in)
            throw std::runtime_error("could not open '" + path + "'");
    }

    double number(const std::string& what)
    {
        std::string tok;
        while (in >> tok) {
            if (tok[0] == '#') {                   // comment: skip the line
                in.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
                continue;
            }
            const char* begin = tok.c_str();
            char* end = 0;
            const double v = std::strtod(begin, &end);
            if (end != begin + tok.size())
                fail(fileName, "invalid value '" + tok + "' while reading " + what);
            return v;
        }
        fail(fileName, "unexpected end of file while reading " + what);
        return 0.0;                                 // not reached
    }

    int count(const std::string& what)
    {
        const double v = number(what);
        if (v < 1.0 || v != std::floor(v))
            fail(fileName, what + " must be a positive integer (read " + num(v) + ")");
        return static_cast<int>(v);
    }

private:
    std::ifstream in;
    std::string fileName;
};

} // namespace

Data::Data()
    : name(),
      nFacilities(0),
      nCustomers(0),
      nScenarios(0),
      s(), f(), p(), c(), lambda(),
      totalCapacity(0.0),
      scenDemand(),
      meanDemand()
{
}

// ----------------------------------------------------------------- reading

void Data::read(const std::string& file)
{
    name = baseName(file);
    Tokens in(file, name);

    nFacilities = in.count("|I| (number of facilities)");
    nCustomers  = in.count("|J| (number of customers)");
    nScenarios  = in.count("|Omega| (number of scenarios)");

    // --- |I| pairs (capacity, fixed cost)
    s.assign(nFacilities, 0.0);
    f.assign(nFacilities, 0.0);
    for (int i = 0; i < nFacilities; ++i) {
        s[i] = in.number("capacity of facility " + num(i));
        f[i] = in.number("fixed cost of facility " + num(i));
    }

    // --- |I| x |J| matrix of unit costs
    c.assign(nFacilities, std::vector<double>(nCustomers, 0.0));
    for (int i = 0; i < nFacilities; ++i)
        for (int j = 0; j < nCustomers; ++j)
            c[i][j] = in.number("unit cost (" + num(i) + "," + num(j) + ")");

    // --- |Omega| blocks (probability, |J| demands)
    p.assign(nScenarios, 0.0);
    lambda.assign(nScenarios, std::vector<double>(nCustomers, 0.0));
    for (int w = 0; w < nScenarios; ++w) {
        p[w] = in.number("probability of scenario " + num(w));
        for (int j = 0; j < nCustomers; ++j)
            lambda[w][j] = in.number("demand (" + num(w) + "," + num(j) + ")");
    }

    computeDerived();
    validate();
}

// ------------------------------------------------------------ derived data

void Data::computeDerived()
{
    totalCapacity = 0.0;
    for (int i = 0; i < nFacilities; ++i) totalCapacity += s[i];

    scenDemand.assign(nScenarios, 0.0);
    for (int w = 0; w < nScenarios; ++w) {
        double total = 0.0;
        for (int j = 0; j < nCustomers; ++j) total += lambda[w][j];
        scenDemand[w] = total;
    }

    // E[lambda_j] = sum_w p^w lambda_j^w (for reporting only).
    meanDemand.assign(nCustomers, 0.0);
    for (int w = 0; w < nScenarios; ++w)
        for (int j = 0; j < nCustomers; ++j)
            meanDemand[j] += p[w] * lambda[w][j];
}

double Data::maxScenarioDemand() const
{
    double worst = 0.0;
    for (std::size_t w = 0; w < scenDemand.size(); ++w)
        worst = std::max(worst, scenDemand[w]);
    return worst;
}

double Data::capacityRatio() const
{
    const double worst = maxScenarioDemand();
    return worst > 0.0 ? totalCapacity / worst : 0.0;
}

bool Data::hasRelativelyCompleteRecourse() const
{
    return totalCapacity >= maxScenarioDemand() - 1e-9;
}

void Data::scaleCapacities(double factor)
{
    if (factor <= 0.0)
        throw std::runtime_error("scaleCapacities: factor must be > 0");
    for (int i = 0; i < nFacilities; ++i) s[i] *= factor;
    computeDerived();
}

// -------------------------------------------------------------- validation

void Data::validate() const
{
    const std::string where = name.empty() ? std::string("instance") : name;

    if (nFacilities < 1 || nCustomers < 1 || nScenarios < 1)
        fail(where, "invalid dimensions (|I| = " + num(nFacilities) +
                    ", |J| = " + num(nCustomers) +
                    ", |Omega| = " + num(nScenarios) + ")");

    if (static_cast<int>(s.size()) != nFacilities ||
        static_cast<int>(f.size()) != nFacilities)
        fail(where, "capacity/fixed-cost vectors have the wrong size");
    if (static_cast<int>(c.size()) != nFacilities)
        fail(where, "cost matrix has the wrong number of rows");
    for (int i = 0; i < nFacilities; ++i) {
        if (static_cast<int>(c[i].size()) != nCustomers)
            fail(where, "cost matrix has the wrong number of columns in row " + num(i));
        if (s[i] < 0.0) fail(where, "negative capacity at facility " + num(i));
        if (f[i] < 0.0) fail(where, "negative fixed cost at facility " + num(i));
        for (int j = 0; j < nCustomers; ++j)
            if (!(c[i][j] == c[i][j]) ||            // NaN
                std::fabs(c[i][j]) == std::numeric_limits<double>::infinity())
                fail(where, "invalid unit cost at (" + num(i) + "," + num(j) + ")");
    }

    if (static_cast<int>(p.size()) != nScenarios ||
        static_cast<int>(lambda.size()) != nScenarios)
        fail(where, "scenario vectors have the wrong size");

    double psum = 0.0;
    for (int w = 0; w < nScenarios; ++w) {
        if (static_cast<int>(lambda[w].size()) != nCustomers)
            fail(where, "scenario " + num(w) + " has the wrong number of customers");
        if (p[w] < 0.0)
            fail(where, "negative probability at scenario " + num(w));
        psum += p[w];
        for (int j = 0; j < nCustomers; ++j)
            if (lambda[w][j] < 0.0)
                fail(where, "negative demand at (" + num(w) + "," + num(j) + ")");
    }
    if (std::fabs(psum - 1.0) > 1e-6)
        fail(where, "probabilities sum to " + num(psum) + ", not 1");
}

// ------------------------------------------------------------------ report

void Data::summary(std::ostream& os) const
{
    const double worst = maxScenarioDemand();

    double expected = 0.0;
    for (int w = 0; w < nScenarios; ++w) expected += p[w] * scenDemand[w];

    os << "instance          : " << (name.empty() ? "(unnamed)" : name) << '\n'
       << "facilities  |I|   : " << nFacilities << '\n'
       << "customers   |J|   : " << nCustomers << '\n'
       << "scenarios   |Om|  : " << nScenarios << '\n'
       << "total capacity    : " << totalCapacity << '\n'
       << "expected demand   : " << expected << '\n'
       << "max scen. demand  : " << worst << '\n'
       << "ratio R           : " << capacityRatio()
       << "  (total capacity / worst demand)\n"
       << "rel. compl. recrs.: " << (hasRelativelyCompleteRecourse() ? "yes" : "NO")
       << "  (opening every facility)\n";

    double fmin = 0.0, fmax = 0.0, smin = 0.0, smax = 0.0, cmin = 0.0, cmax = 0.0;
    if (nFacilities > 0 && nCustomers > 0) {
        fmin = *std::min_element(f.begin(), f.end());
        fmax = *std::max_element(f.begin(), f.end());
        smin = *std::min_element(s.begin(), s.end());
        smax = *std::max_element(s.begin(), s.end());
        cmin = cmax = c[0][0];
        for (int i = 0; i < nFacilities; ++i)
            for (int j = 0; j < nCustomers; ++j) {
                cmin = std::min(cmin, c[i][j]);
                cmax = std::max(cmax, c[i][j]);
            }
    }
    os << "capacity s_i      : [" << smin << ", " << smax << "]\n"
       << "fixed cost f_i    : [" << fmin << ", " << fmax << "]\n"
       << "unit cost c_ij    : [" << cmin << ", " << cmax << "]\n";
}

void Data::dump(std::ostream& os) const
{
    const std::ios_base::fmtflags flags = os.flags();
    const std::streamsize         prec  = os.precision();

    summary(os);

    os << "\nfacilities (i: s_i, f_i)\n";
    for (int i = 0; i < nFacilities; ++i)
        os << "  " << std::setw(4) << i << ": " << std::setw(12) << s[i]
           << ' ' << std::setw(12) << f[i] << '\n';

    os << "\ncustomers (j: E[lambda_j])\n";
    for (int j = 0; j < nCustomers; ++j)
        os << "  " << std::setw(4) << j << ": " << std::setw(12) << meanDemand[j] << '\n';

    os << "\nunit cost c_ij (rows = facilities)\n";
    for (int i = 0; i < nFacilities; ++i) {
        os << "  " << std::setw(4) << i << ':';
        for (int j = 0; j < nCustomers; ++j)
            os << ' ' << std::setw(9) << std::fixed << std::setprecision(3) << c[i][j];
        os << '\n';
    }

    os << "\ndemand per scenario (p^w | lambda_j^w)\n";
    for (int w = 0; w < nScenarios; ++w) {
        os << "  " << std::setw(5) << w << ": " << std::setw(10) << p[w] << " |";
        for (int j = 0; j < nCustomers; ++j)
            os << ' ' << std::setw(8) << std::fixed << std::setprecision(2) << lambda[w][j];
        os << "  (total " << scenDemand[w] << ")\n";
    }

    os.flags(flags);
    os.precision(prec);
}
