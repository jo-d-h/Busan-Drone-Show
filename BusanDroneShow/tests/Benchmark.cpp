#include "Collision.h"
#include "Transition.h"
#include <iostream>
#include <fstream>
namespace Tests
{
int RunBenchmark()
{
    Transition::Prepare();
    std::ofstream f("benchmark.csv");
    f << "show_time,brute_ms,fast_check_ms,brute_pairs,fast_pairs,violations,reference_grid_ms,"
         "certified\n";
    for (int i = 0; i < 12; ++i)
    {
        double t = i * 7.5;
        auto a = Transition::Evaluate(t), b = Transition::Evaluate(t + 1.0 / 60);
        auto brute = Collision::CheckAllPairs(a, b), grid = Collision::Check(a, b);
        auto reference = Collision::CheckGrid(a, b);
        if (brute.hasCollision || grid.hasCollision)
        {
            std::cerr << "Unexpected unsafe frame\n";
            return 1;
        }
        f << t << ',' << brute.elapsedMs << ',' << grid.elapsedMs << ',' << brute.checkedPairCount
          << ',' << grid.checkedPairCount << ',' << grid.pairs.size() << ',' << reference.elapsedMs
          << ',' << grid.separationCertified << '\n';
        std::cout << t << "s: all " << brute.elapsedMs << " ms; fast " << grid.elapsedMs
                  << " ms; reference grid " << reference.elapsedMs << " ms\n";
    }
    return 0;
}
} // namespace Tests
