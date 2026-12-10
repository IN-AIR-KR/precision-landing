#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <cmath>
#include <iterator>

// Fixed-lag replay of the existing six-state constant-velocity KF. Keep both
// prediction ticks and observations: a delayed correction must replay later
// measurements too, and cannot be applied to an already-current state.
class DelayedTargetFilter
{
public:
    struct State {
        int64_t stamp_ns = 0;
        Eigen::Matrix<double,6,1> x = Eigen::Matrix<double,6,1>::Zero();
        Eigen::Matrix<double,6,6> P = Eigen::Matrix<double,6,6>::Zero();
    };

    void configure(double accel_noise, double position_noise, int64_t history_ns, bool delayed_updates = true)
    {
        if (!std::isfinite(accel_noise) || accel_noise <= 0 || !std::isfinite(position_noise) || position_noise <= 0 || history_ns <= 0)
            throw std::invalid_argument("Delayed KF requires positive finite noise and history");
        _accel_noise = accel_noise; _position_noise = position_noise; _history_ns = history_ns;
        _delayed_updates = delayed_updates; reset();
    }
    void reset() { _initialized = false; _events.clear(); _current = {}; _base = {}; _innovation.setZero(); _last_measurement_stamp.reset(); }
    bool initialized() const { return _initialized; }
    const State& state() const { return _current; }
    const Eigen::Vector3d& innovation() const { return _innovation; }

    void advanceTo(int64_t stamp_ns)
    {
        if (!_initialized || stamp_ns <= _current.stamp_ns) return;
        State next = _current;
        predict(next, stamp_ns);
        if (_delayed_updates) _events.push_back({stamp_ns, {}, next});
        _current = next;
        prune();
    }

    bool observe(int64_t stamp_ns, const Eigen::Vector3d& z, int64_t now_ns)
    {
        if (!z.allFinite() || stamp_ns > now_ns || now_ns < 0 || stamp_ns < 0) return false;
        if (stamp_ns < now_ns-_history_ns) return false;
        if (!_delayed_updates && _last_measurement_stamp && stamp_ns <= *_last_measurement_stamp) return false;
        if (!_initialized) {
            _base = {};
            _base.stamp_ns = _delayed_updates ? stamp_ns : now_ns;
            _base.x.head<3>() = z;
            _base.P.topLeftCorner<3,3>() = Eigen::Matrix3d::Identity() * _position_noise * _position_noise;
            _base.P.bottomRightCorner<3,3>() = Eigen::Matrix3d::Identity() * 4.0;
            _current = _base; _initialized = true; _innovation.setZero();
            _last_measurement_stamp = stamp_ns;
            advanceTo(now_ns);
            return true;
        }
        if (!_delayed_updates) {
            // Ablation: geometry is still computed at capture time, but this ordinary
            // KF treats the resulting old position as a measurement of the current state.
            advanceTo(now_ns);
            _innovation = z-_current.x.head<3>();
            correct(_current, _innovation);
            _last_measurement_stamp = stamp_ns;
            return true;
        }
        if (stamp_ns <= _base.stamp_ns || stamp_ns < now_ns-_history_ns) return false;
        auto i = std::upper_bound(_events.begin(), _events.end(), stamp_ns,
            [](int64_t t, const auto& e) { return t < e.stamp_ns; });
        if (i != _events.begin() && std::prev(i)->stamp_ns == stamp_ns && std::prev(i)->measurement) return false;
        i = _events.insert(i, {stamp_ns, z, {}});
        State replay = i == _events.begin() ? _base : std::prev(i)->after;
        bool new_measurement = true;
        for (; i != _events.end(); ++i) {
            predict(replay, i->stamp_ns);
            if (i->measurement) {
                const Eigen::Vector3d residual = *i->measurement-replay.x.head<3>();
                if (new_measurement) { _innovation = residual; new_measurement = false; }
                correct(replay, residual);
            }
            i->after = replay;
        }
        _current = replay;
        advanceTo(now_ns);
        prune();
        return true;
    }
private:
    struct Event { int64_t stamp_ns; std::optional<Eigen::Vector3d> measurement; State after; };
    bool _initialized = false;
    bool _delayed_updates = true;
    std::optional<int64_t> _last_measurement_stamp;
    double _accel_noise = 1.0, _position_noise = 0.1;
    int64_t _history_ns = 2'000'000'000LL;
    State _base, _current;
    std::deque<Event> _events;
    Eigen::Vector3d _innovation = Eigen::Vector3d::Zero();

    void predict(State& s, int64_t stamp_ns) const
    {
        const double dt = static_cast<double>(stamp_ns-s.stamp_ns) * 1e-9;
        if (dt <= 0) return;
        Eigen::Matrix<double,6,6> F = Eigen::Matrix<double,6,6>::Identity();
        F.topRightCorner<3,3>() = Eigen::Matrix3d::Identity() * dt;
        Eigen::Matrix<double,6,6> Q = Eigen::Matrix<double,6,6>::Zero();
        Q.topLeftCorner<3,3>() = Eigen::Matrix3d::Identity() * (.25*dt*dt*dt*dt);
        Q.topRightCorner<3,3>() = Eigen::Matrix3d::Identity() * (.5*dt*dt*dt);
        Q.bottomLeftCorner<3,3>() = Q.topRightCorner<3,3>();
        Q.bottomRightCorner<3,3>() = Eigen::Matrix3d::Identity() * (dt*dt);
        s.x = F*s.x; s.P = F*s.P*F.transpose()+Q*(_accel_noise*_accel_noise); s.stamp_ns = stamp_ns;
    }
    void correct(State& s, const Eigen::Vector3d& residual) const
    {
        const Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * (_position_noise*_position_noise);
        const Eigen::Matrix3d S = s.P.topLeftCorner<3,3>()+R;
        const Eigen::Matrix<double,6,3> K = S.ldlt().solve(s.P.leftCols<3>().transpose()).transpose();
        s.x += K*residual;
        Eigen::Matrix<double,6,6> A = Eigen::Matrix<double,6,6>::Identity();
        A.leftCols<3>() -= K;
        // Joseph form preserves covariance symmetry/positive semidefiniteness during replay.
        s.P = A*s.P*A.transpose()+K*R*K.transpose();
        s.P = (s.P+s.P.transpose()).eval()*.5;
    }
    void prune()
    {
        while (!_events.empty() && _events.front().stamp_ns < _current.stamp_ns-_history_ns) {
            _base = _events.front().after; _events.pop_front();
        }
    }
};
