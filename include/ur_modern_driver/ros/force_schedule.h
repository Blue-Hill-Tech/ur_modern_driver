#pragma once

#include <cmath>
#include <numeric>

namespace force_turn
{
// Use the same field names on the action and the wire message.
template<class T>
double turnDuration(const T& a)
{
  return std::accumulate(a.force_durations.begin(), a.force_durations.end(), 0.);
}

template<class T>
bool validSchedule(const T& a)
{
  const auto& torques = a.force_torques;
  if (torques.empty() || torques.size() > 8 || torques.size() != a.force_durations.size() ||
      !a.force_compliance[5]) return false;
  for (size_t i = 0; i < torques.size(); ++i)
  {
    const double t = torques[i], s = a.force_durations[i];
    if (!(std::abs(t) >= 0.01 && std::abs(t) <= 10 && t * torques.front() > 0 &&
          s >= 0.3 && s <= 8)) return false;
  }
  const double bounds[] = {0.015, 0.015, 0.02, 0.1, 0.1, 1.5};
  for (size_t i = 0; i < 6; ++i)
  {
    const double d = a.distance_threshold[i];
    if (a.force_compliance[i] > 1 || (!a.force_compliance[i] && d != 0) ||
        !(std::abs(d) <= bounds[i])) return false;
  }
  return a.distance_threshold[5] * torques.front() >= 0 && turnDuration(a) >= 0.5 && turnDuration(a) <= 8;
}

template<class A, class B>
bool sameSchedule(const A& a, const B& b)
{
  return a.force_torques == b.force_torques && a.force_durations == b.force_durations &&
         a.force_compliance == b.force_compliance && a.distance_threshold == b.distance_threshold;
}

template<class A, class B>
void copySchedule(A& to, const B& from)
{
  to.force_torques = from.force_torques;
  to.force_durations = from.force_durations;
  to.force_compliance = from.force_compliance;
  to.distance_threshold = from.distance_threshold;
}
}
