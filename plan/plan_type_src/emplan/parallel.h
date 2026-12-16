#pragma once

#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

namespace emplan_detail {
// SL 和 ST 共用 TBB 调度器，限制单次规划的并发度，给仿真和控制节点留出 CPU。
inline tbb::task_arena& PlanningArena()
{
    static tbb::task_arena arena(4);
    return arena;
}

template <typename Index, typename Function>
void ParallelFor(Index count, const Function& process)
{
    PlanningArena().execute([&] { tbb::parallel_for(Index{0}, count, process); });
}
}  // namespace emplan_detail
