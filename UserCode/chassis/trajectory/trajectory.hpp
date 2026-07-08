/**
 * @file    trajectory.hpp
 * @author  syhanjin
 * @date    2026-06-28
 * @brief   Brief description of the file
 *
 * Detailed description (optional).
 *
 */
#pragma once
#include "Config.hpp"
#include "trajectory_resampler.hpp"
#include "dists/trajectory_traj_1.hpp"
#include "dists/trajectory_traj_2.hpp"
#include "dists/trajectory_traj_3.hpp"
#include "dists/trajectory_traj_4.hpp"
#include "dists/trajectory_traj_5.hpp"
#include "dists/trajectory_traj_6.hpp"
#include "dists/trajectory_traj_7.hpp"
#include "dists/trajectory_traj_8.hpp"
namespace Config::TrajectoryOffline
{

constexpr float dt = 0.01f;

struct TrajectoryData
{
    const planning::trajectory::TrajectoryPoint8* points{};
    size_t                                        count{};
};

namespace traj1
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_1::kPointCount,
                                                    kSpeedRatio1_3);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_1::kPointCount,
                                                 PointCount>(planning::trajectory::traj_1::kPoints,
                                                             kSpeedRatio1_3);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj1
namespace traj2
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_2::kPointCount,
                                                    kSpeedRatio1_3);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_2::kPointCount,
                                                 PointCount>(planning::trajectory::traj_2::kPoints,
                                                             kSpeedRatio1_3);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj2
namespace traj3
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_3::kPointCount,
                                                    kSpeedRatio1_3);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_3::kPointCount,
                                                 PointCount>(planning::trajectory::traj_3::kPoints,
                                                             kSpeedRatio1_3);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj3
namespace traj4
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_4::kPointCount,
                                                    kSpeedRatio4_5);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_4::kPointCount,
                                                 PointCount>(planning::trajectory::traj_4::kPoints,
                                                             kSpeedRatio4_5);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj4
namespace traj5
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_5::kPointCount,
                                                    kSpeedRatio4_5);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_5::kPointCount,
                                                 PointCount>(planning::trajectory::traj_5::kPoints,
                                                             kSpeedRatio4_5);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj5
namespace traj6
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_6::kPointCount,
                                                    kSpeedRatio6_7);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_6::kPointCount,
                                                 PointCount>(planning::trajectory::traj_6::kPoints,
                                                             kSpeedRatio6_7);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj6
namespace traj7
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_7::kPointCount,
                                                    kSpeedRatio6_7);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_7::kPointCount,
                                                 PointCount>(planning::trajectory::traj_7::kPoints,
                                                             kSpeedRatio6_7);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj7
namespace traj8
{

constexpr size_t PointCount =
        planning::trajectory::computeResampledCount(planning::trajectory::traj_8::kPointCount,
                                                    kSpeedRatio8);

constexpr auto Points =
        planning::trajectory::resampleTrajectory<planning::trajectory::traj_8::kPointCount,
                                                 PointCount>(planning::trajectory::traj_8::kPoints,
                                                             kSpeedRatio8);

constexpr float Duration = static_cast<float>(PointCount - 1) * dt;
} // namespace traj8

inline TrajectoryData trajectoryById(const int traj_id)
{
    switch (traj_id)
    {
    case 1:
        return { traj1::Points.data(), traj1::PointCount };
    case 2:
        return { traj2::Points.data(), traj2::PointCount };
    case 3:
        return { traj3::Points.data(), traj3::PointCount };
    case 4:
        return { traj4::Points.data(), traj4::PointCount };
    case 5:
        return { traj5::Points.data(), traj5::PointCount };
    case 6:
        return { traj6::Points.data(), traj6::PointCount };
    case 7:
        return { traj7::Points.data(), traj7::PointCount };
    case 8:
        return { traj8::Points.data(), traj8::PointCount };
    default:
        return {};
    }
}

// 查看重采样后轨迹内存占用：
//   arm-none-eabi-nm -S build/*.elf | grep -E "traj[1-8].*Points"
// 或在 .map 文件中搜索 trajN::Points

} // namespace Config::TrajectoryOffline
