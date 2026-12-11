//
// Created by andreanistico on 13/06/17.
//

#ifndef MOCAP2MAV_TAKEOFF_HPP
#define MOCAP2MAV_TAKEOFF_HPP

#include "Command.hpp"
#include "common/conversions.h"

#include <algorithm>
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

    // x/y/yaw follow the drone while it is still on the ground and freeze once it is
    // kLiftOffM above the lowest height seen: the task can arrive at start-up, before
    // any drone position (then (0,0)) or before arming, so the first tick is not a
    // safe moment to take the hold point.
    static constexpr double kLiftOffM = 0.10;
    bool   _xyLocked = false;
    double _zGround  = std::numeric_limits<double>::infinity();

    /**
     * @brief Such method is called inside execute function
     * @details It sends the command for the motor with the actual x and y position, yaw angle
     * and with the desired height to reach taken as a param.
     */

    void takeoff() {
        //Save initial state if we have a new task
        if (_newTask) {
            _xyLocked = false;
            _zGround  = std::numeric_limits<double>::infinity();
            _newTask  = false;
        }
        if (!_xyLocked) {
            _xin   = _state->getX();
            _yin   = _state->getY();
            _yawin = _state->getYawFromQuat();
            _zGround = std::min(_zGround, _state->getZ());
            if (_state->getZ() > _zGround + kLiftOffM) _xyLocked = true;   // lifted off: hold here
        }

        //Take off procedure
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

    /** Where the drone left the ground: x/y and the lowest z seen, frozen at lift-off.
     *  False until a position has been seen (the task can start before the first one). */
    bool groundPoint(double& x, double& y, double& z) const {
        if (!std::isfinite(_zGround)) return false;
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
