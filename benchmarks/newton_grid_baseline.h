#ifndef TROCHOIDS_NEWTON_GRID_BASELINE_H
#define TROCHOIDS_NEWTON_GRID_BASELINE_H

#include <math.h>
#include <limits>
#include <utility>

#include "trochoids/trochoids.h"

const double EPSILON = 1e-7;
const double M_2PI = 2.0*M_PI;

// Our implementation of the original method for the BBB types (Techy's dissertation, 2009), which
// paper_benchmarks.cpp times the library's solver against. It solves two equations for t_a, the end
// of the first turn, and T, the arrival time, with Newton's method from a grid of guesses.
// The functions are outside the class, as in the program that the paper timed. Inside it, GCC
// inlines them and the times are about 20% lower.
class NewtonGridBBB
{
public:
    // LRL: del1 = 1, RLR: del1 = -1
    NewtonGridBBB(const trochoids::Trochoid::Problem &problem, double del1);

    // Arrival time of the fastest path found, infinity if there is none
    double solve(int grid_samples);

private:
    std::pair<double,double> func2D(std::pair<double,double> t);

    std::pair<double,double> findh(double t_a, double T);

    std::pair<double,double> newtonRaphson2D(double t1, double t2, int idx_max);

    trochoids::Trochoid::Problem problem;
    double del1, del2, v, w, vw, phi1, psi_w, psif_trochoidal, xt10, yt10;
    // The heading at the second switch is only fixed up to a half turn, so solve() tries both cases.
    int bbb_branch = 0;
};

NewtonGridBBB::NewtonGridBBB(const trochoids::Trochoid::Problem &problem, double del1)
    : problem(problem), del1(del1), del2(-del1)
{
    psi_w = trochoids::WrapTo2Pi(atan2(problem.wind[1], problem.wind[0]));
    double x0 = problem.X0[0] * cos(psi_w) + problem.X0[1] * sin(psi_w);
    double y0 = -problem.X0[0] * sin(psi_w) + problem.X0[1] * cos(psi_w);
    v = problem.v;
    w = v / (1 / problem.max_kappa);
    vw = sqrt(pow(problem.wind[1], 2) + pow(problem.wind[0], 2));
    phi1 = trochoids::WrapTo2Pi(problem.X0[2] - psi_w);
    psif_trochoidal = trochoids::WrapTo2Pi(problem.Xf[2] - psi_w);
    xt10 = x0 - (v / (del1 * w)) * sin(phi1);
    yt10 = y0 + (v / (del1 * w)) * cos(phi1);
}

std::pair<double,double> NewtonGridBBB::func2D(std::pair<double,double> t)
{
    double xf = problem.Xf[0] * cos(psi_w) + problem.Xf[1] * sin(psi_w);
    double yf = -problem.Xf[0] * sin(psi_w) + problem.Xf[1] * cos(psi_w);
    double inside1 = del1 * w * t.first + phi1;
    double inside2 = del2 * w * t.second/2.0 + psif_trochoidal/2.0 + del1 * w * t.first + phi1/2.0
                     + M_PI * bbb_branch;
    double xt30 = xf - (v/(del1 * w)) * sin(psif_trochoidal) - vw * t.second;
    double yt30 = yf + (v/(del1 * w)) * cos(psif_trochoidal);
    double f1 = ((2 * v)/(del1 * w)) * sin(inside1) + xt10 - xt30 + ((2 * v)/(del2 * w)) * sin(inside2);
    double f2 = (-(2 * v)/(del1 * w)) * cos(inside1) + yt10 - yt30 - ((2 * v)/(del2 * w)) * cos(inside2);
    return std::make_pair(f1,f2);
}

std::pair<double,double> NewtonGridBBB::findh(double t_a, double T) {
    double inside1 = del1 * w * t_a + phi1;
    double inside2 = del2 * w * T/2.0 + psif_trochoidal/2.0 + del1 * w * t_a + phi1/2.0
                     + M_PI * bbb_branch;
    double a = 2 * v * cos(inside1) + 2 * v * (del1/del2) * cos(inside2);
    double b = vw + v * cos(inside2);
    double c = 2 * v * sin(inside1) + 2 * v * (del1/del2) * sin(inside2);
    double d = v * sin(inside2);
    // matrix is not invertible
    double det = a * d - b * c;
    if (abs(det) <= EPSILON) {
        return std::make_pair(-1,-1);
    }
    std::pair<double,double> f = func2D(std::make_pair(t_a,T));
    double h1 = (d * f.first - b * f.second)/det;
    double h2 = (a * f.second - c * f.first)/det;
    return std::make_pair(h1,h2);
}

std::pair<double,double> NewtonGridBBB::newtonRaphson2D(double t1, double t2, int idx_max) {
    std::pair<double,double> h = findh(t1,t2);
    // pair doesn't work
    if (h.first == -1) {
        return h;
    }
    int iter = 0;
    while (abs(h.first) >= EPSILON || abs(h.second) >= EPSILON) {
        t1 = t1 - h.first;
        t2 = t2 - h.second;
        iter = iter + 1;
        if (iter > idx_max)
        {
            break;
        }
        h = findh(t1,t2);
        if (h.first == -1) {
            return h;
        }
    }
    return std::make_pair(t1,t2);
}

double NewtonGridBBB::solve(int grid_samples)
{
    double t_2pi = (2 * M_PI / w);
    double step_size = (2 * t_2pi) / static_cast<double>(grid_samples);
    double best = std::numeric_limits<double>::infinity();
    for (bbb_branch = 0; bbb_branch < 2; ++bbb_branch)
    {
        for (double t_a = 0; t_a < 2 * t_2pi; t_a = t_a + step_size)
        {
            for (double T = 0; T <= 2 * t_2pi; T = T + step_size)
            {
                std::pair<double,double> t = newtonRaphson2D(t_a, T, 1000);
                std::pair<double,double> val = func2D(t);
                if (!(abs(val.first) <= EPSILON && abs(val.second) <= EPSILON))
                {
                    continue;
                }
                for (int k = -4; k <= 4; ++k)
                {
                    double t_b = t.first + t.second/2
                                 + (psif_trochoidal - phi1 + M_2PI*(bbb_branch + 2*k))/(2*del2*w);
                    bool in_bounds = (0 <= t.first && t.first < 2 * t_2pi && t.first < t_b &&
                        0 <= t.second && t.second <= 2 * t_2pi && t_b < t.second);
                    if (in_bounds && t.second < best)
                    {
                        best = t.second;
                    }
                }
            }
        }
    }
    return best;
}

#endif  // TROCHOIDS_NEWTON_GRID_BASELINE_H
