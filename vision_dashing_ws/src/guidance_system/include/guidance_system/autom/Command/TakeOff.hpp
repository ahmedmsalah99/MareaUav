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

    // Hold point and ground point, taken once from the first valid drone pose of the task
    // (see takeoff()): the drone is held there from the start, near the ground too.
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
        // Lock the hold point (x/y/yaw) and the ground point (z) once, on the first tick
        // with a valid drone pose, and hold it from then on. The task can arrive at
        // start-up before any drone position: until the pose is valid the setpoint
        // follows the state (nothing is sent to a place the drone never was).
        if (!_xyLocked) {
            _xin   = _state->getX();
            _yin   = _state->getY();
            _yawin = _state->getYawFromQuat();
            _zGround = _state->getZ();
            if (_state->IsValid && std::isfinite(_xin) && std::isfinite(_yin) && std::isfinite(_zGround))
                _xyLocked = true;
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
    TakeOff(MavState *_state, MavState *_comm,exec::task *_actualTask) :
            Command(_state, _comm, _actualTask){}

    /** Where the take-off started (first valid pose of the task), once locked. */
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
