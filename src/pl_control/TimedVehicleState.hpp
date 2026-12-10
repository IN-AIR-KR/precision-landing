#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>
#include <cmath>
#include <iterator>

// Map Agent/system-clock sample stamps to the camera/ROS clock. In simulation
// these are different epochs and may advance at different rates. Never use a
// single fixed offset or receive-time as the sample timestamp.
class SampleClock
{
public:
    bool record(int64_t system_ns, int64_t ros_ns)
    {
        const bool jumped = !_pairs.empty() &&
            (system_ns < _pairs.back().first || ros_ns < _pairs.back().second);
        if (jumped) _pairs.clear();
        if (_pairs.empty() || system_ns > _pairs.back().first) _pairs.emplace_back(system_ns, ros_ns);
        while (_pairs.size() > 2 && system_ns - _pairs[1].first > 3'000'000'000LL) _pairs.pop_front();
        return jumped;
    }

    std::optional<int64_t> toRos(int64_t sample_system_ns) const
    {
        if (_pairs.empty() || sample_system_ns < _pairs.front().first || sample_system_ns > _pairs.back().first) return {};
        const auto b = std::lower_bound(_pairs.begin(), _pairs.end(), sample_system_ns,
            [](const auto& p, int64_t t) { return p.first < t; });
        if (b->first == sample_system_ns) return b->second;
        const auto a = std::prev(b);
        if (b->first - a->first > 200'000'000) return {};
        const double alpha = static_cast<double>(sample_system_ns-a->first) / (b->first-a->first);
        return a->second + static_cast<int64_t>(std::llround(alpha * (b->second-a->second)));
    }
private:
    std::deque<std::pair<int64_t, int64_t>> _pairs;
};

struct TimedVehiclePose {
    Eigen::Vector3d position;
    Eigen::Quaterniond attitude;
};

class VehicleStateHistory
{
    template<typename Value> using Buffer = std::deque<std::pair<int64_t, Value>>;
    Buffer<Eigen::Vector3d> _position;
    Buffer<Eigen::Quaterniond> _attitude;
    int64_t _duration_ns = 2'000'000'000LL;

    template<typename Value>
    void insert(Buffer<Value>& buffer, int64_t t, const Value& value)
    {
        const auto i = std::lower_bound(buffer.begin(), buffer.end(), t,
            [](const auto& p, int64_t stamp) { return p.first < stamp; });
        if (i != buffer.end() && i->first == t) return;
        buffer.insert(i, {t, value});
        while (buffer.size() > 2 && buffer.back().first-buffer[1].first > _duration_ns) buffer.pop_front();
    }

    template<typename Value, typename Interpolate>
    std::optional<Value> at(const Buffer<Value>& b, int64_t t, Interpolate interpolate) const
    {
        if (b.empty() || t < b.front().first || t > b.back().first) return {};
        const auto hi = std::lower_bound(b.begin(), b.end(), t,
            [](const auto& p, int64_t stamp) { return p.first < stamp; });
        if (hi->first == t) return hi->second;
        const auto lo = std::prev(hi);
        if (hi->first-lo->first > 200'000'000) return {};
        return interpolate(lo->second, hi->second, static_cast<double>(t-lo->first)/(hi->first-lo->first));
    }
public:
    void setDuration(int64_t ns) { _duration_ns = ns; clear(); }
    bool receivedThrough(int64_t t) const
    {
        return !_position.empty() && !_attitude.empty() &&
            _position.back().first >= t && _attitude.back().first >= t;
    }
    void clear() { _position.clear(); _attitude.clear(); }
    void position(int64_t t, const Eigen::Vector3d& p) { if (p.allFinite()) insert(_position, t, p); }
    void attitude(int64_t t, const Eigen::Quaterniond& q)
    {
        if (q.coeffs().allFinite() && q.norm() > 1e-9) insert(_attitude, t, q.normalized());
    }
    std::optional<TimedVehiclePose> at(int64_t t) const
    {
        const auto p = at(_position, t, [](const auto& a, const auto& b, double f) { return Eigen::Vector3d(a+(b-a)*f); });
        const auto q = at(_attitude, t, [](const auto& a, const auto& b, double f) { return a.slerp(f,b); });
        if (!p || !q) return {};
        return TimedVehiclePose{*p, *q};
    }
};
