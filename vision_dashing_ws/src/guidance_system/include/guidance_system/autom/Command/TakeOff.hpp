//
// Created by andreanistico on 13/06/17.
//

#ifndef MOCAP2MAV_TAKEOFF_HPP
#define MOCAP2MAV_TAKEOFF_HPP

#include "Command.hpp"
#include "common/conversions.h"

#include <cmath>
#include <limits>

/** @ingroup Automatic
 * @brief Derived class of the Command class.
 * @details Such class implements the TakeOff Action.
 * Basically, it allows the drone to take off reaching a desired altitude.
 */

class TakeOff : public Command{

private:

    /**
     * Initial X position of the drone
     */
    
    double _xin;

    /**
     * Initial Y position of the drone
     */
    
    double _yin;
    
    /**
     * Initial yaw position of the drone
     */

    double _yawin;

    // Start point: x/y/yaw (hold) and z (ground point for the abort), locked once
    // when the drone is armed with a fresh pose (set by Automatic each tick) and
    // held until disarmed (a pose dropout in the air does not release it). While
    // disarmed the setpoint follows the drone (motors off, harmless), so the point is
    // never taken from a pose before arming (before mocap was fused, or (0,0,0)).
    bool   _armed     = false;
    bool   _poseFresh = false;
    bool   _xyLocked = false;
    double _zGround  = std::numeric_limits<double>::infinity();

    /**
     * @brief Such method is called inside execute function
     * @details It sends the command for the motor with the actual x and y position, yaw angle
     * and with the desired height to reach taken as a param.
     */

    void takeoff() {
        if (_newTask) {
            _xyLocked = false;
            _newTask  = false;
        }
        if (!_armed) _xyLocked = false;        // disarmed: follow, lock again at the next arming
        if (!_xyLocked) {
            _xin     = _state->getX();
            _yin     = _state->getY();
            _yawin   = _state->getYawFromQuat();
            _zGround = _state->getZ();
            if (_armed && _poseFresh) _xyLocked = true;   // armed, fresh pose: hold this point
        }
        _comm->setType(MavState::type::POSITION);
        double height = _actualTask->params[0];

        _comm->setX((float)_xin);
        _comm->setY((float)_yin);
        _comm->setZ((float)height);

        // Commanded yaw = -measured yaw (bridge_node flips the sign; see Lander.cpp setYaw(-yaw_plat)),
        // so the drone keeps the heading it took off with whatever it is (was only right at yaw 0).
        Eigen::Quaterniond q = getQuatFromYaw(-_yawin);

        _comm->setOrientation((float)q.w(),(float)q.x(),(float)q.y(),(float)q.z());
    }


public:
    /** Set by Automatic each tick: PX4 arming state and drone-pose freshness. */
    void setArmed(bool armed, bool poseFresh) { _armed = armed; _poseFresh = poseFresh; }

    TakeOff(MavState *_state, MavState *_comm,exec::task *_actualTask) :
            Command(_state, _comm, _actualTask){}

    /** Where the take-off started (pose at arming), once locked. */
    bool groundPoint(double& x, double& y, double& z) const {
        if (!_xyLocked) return false;
        x = _xin; y = _yin; z = _zGround;
        return true;
    }

    /**
     * @brief Method inherited from the base class
     */

    void execute() override {
        takeoff();
    }

};
#endif //MOCAP2MAV_TAKEOFF_HPP
