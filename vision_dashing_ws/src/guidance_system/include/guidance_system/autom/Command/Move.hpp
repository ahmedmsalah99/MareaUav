
#ifndef MOCAP2MAV_MOVE_HPP
#define MOCAP2MAV_MOVE_HPP

#include "Command.hpp"

/** @ingroup Automatic
 * @brief Derived class of the Command class
 * @details Such class implements the Move Action
 * Basically, it allows the drone to reach a desired position
 */

class Move : public Command{

private:

    /**
     * @brief Such method is called inside execute function
     * @details It sends the command with the desired position
     */

    /**
     * Yaw of the drone when the move started: kept for the whole move (like TakeOff),
     * so flying to a point never turns the drone. The landing aligns to the pad itself.
     */
    double _yawin;

    void move()
    {
        if (_newTask) {
            _yawin = _state->getYawFromQuat();
            _newTask = false;
        }
        _comm->setType(MavState::type::POSITION);
        double alpha = _actualTask->params[0];
        *(this->_comm) = calculatePositionInterm(alpha,*_actualTask,*_state);
    }


    /**
     * @brief Such method is called by move method
     * @details It implements middle position setpoint
     * @param alpha Carrot value
     * @param target Target position of the drone
     * @param state Actual position of the drone
     * @return command to give to the motor
     */
    MavState calculatePositionInterm(const double alpha, const exec::task target, const MavState state)
    {
        std::cout << "target " << target.x << " " << target.y << " " << target.z << std::endl;
        double positionError[3] = {target.x - state.getX() ,target.y - state.getY() , target.z - state.getZ()};
        MavState comm;
        double dist = sqrt(pow(positionError[0],2) + pow(positionError[1],2) + pow(positionError[2],2));
        std::cout << "fabs(dist) " << fabs(dist) << " alpha " << alpha << " fabs(dist) <= alpha " << (fabs(dist) <= alpha) << std::endl;
        comm.setX((float)target.x);
        comm.setY((float)target.y);
        comm.setZ((float)target.z);
        //Publish

        // This logic is useful, but in new PX4 it causes a bare movement
        // /fmu/in/trajectory_planner takes a point that is far directly
        
        // if(fabs(dist) <= alpha)
        // {
        //     comm.setX((float)target.x);
        //     comm.setY((float)target.y);
        //     comm.setZ((float)target.z);
        // }
        // else if(fabs(dist) > alpha)
        // {

        //     double incrementVect[3];
        //     //Normalize
        //     positionError[0] = positionError[0] / dist;
        //     positionError[1] = positionError[1] / dist;
        //     positionError[2] = positionError[2] / dist;

        //     //Calculate relative motion to actual position
        //     incrementVect[0] = positionError[0] * alpha;
        //     incrementVect[1] = positionError[1] * alpha;
        //     incrementVect[2] = positionError[2] * alpha;

        //     comm.setX(state.getX() + (float)incrementVect[0]);
        //     comm.setY(state.getY() + (float)incrementVect[1]);
        //     comm.setZ(state.getZ() + (float)incrementVect[2]);
        // }
        // Hold the yaw the move started with (target.yaw used to point the nose at the
        // target, e.g. towards the pad: a needless turn, undone again by the landing).
        // Commanded yaw = -measured yaw (bridge_node flips the sign; see Lander.cpp setYaw(-yaw_plat)).
        Eigen::Quaterniond q_interm = yawToQuaternion(-_yawin);

        comm.setOrientation(q_interm);
        // std::cout << fabs(dist) << std::endl;
        return comm;

    }

public:
    Move(MavState *_state, MavState *_comm,exec::task *_actualTask) : Command(_state, _comm, _actualTask) {}

    /**
     * @brief Method inherited from the base class
     */

    void execute() override {
        move();
    }

};
#endif //MOCAP2MAV_MOVE_HPP
