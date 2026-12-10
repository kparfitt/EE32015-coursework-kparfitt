-- IK script elements based heavily on official tutorial found here: https://manual.coppeliarobotics.com/en/inverseKinematicsTutorial.htm
function sysCall_init()
    sim = require('sim')
    simIK = require('simIK')
    
    -- Set up inverse kinematics
    simBase = sim.getObject('..')
    simTip = sim.getObject('../tip')
    simTarget = sim.getObject('../target')
    simJointsName = {'../base_swivel_joint', '../base_arm_pivot', '../arm_pivot_joint_1', '../arm_pivot_joint_2'}
    simJoints = {}
    for s = 1, #simJointsName, 1 do
        simJoints[s] = sim.getObject(simJointsName[s])
    end
    ikJoints = {}
    -- create an IK environment:
    ikEnv = simIK.createEnvironment()
    -- create a dummy in the IK environment: 
    ikBase = simIK.createDummy(ikEnv)
    -- set that dummy into the same pose as its CoppeliaSim counterpart: 
    simIK.setObjectMatrix(ikEnv, ikBase, -1, sim.getObjectMatrix(simBase)) 
    local parent = ikBase
    for i = 1, #simJoints, 1 do -- loop through all joints
        -- create a joint in the IK environment:
        ikJoints[i] = simIK.createJoint(ikEnv, simIK.jointtype_revolute)
        -- set it into IK mode: 
        simIK.setJointMode(ikEnv, ikJoints[i], simIK.jointmode_ik)
        -- set the same joint limits as its CoppeliaSim counterpart joint: 
        local cyclic, interv = sim.getJointInterval(simJoints[i])
        simIK.setJointInterval(ikEnv, ikJoints[i], cyclic, interv)
        -- set the same joint lin./ang. position as its CoppeliaSim counterpart joint: 
        simIK.setJointPosition(ikEnv, ikJoints[i], sim.getJointPosition(simJoints[i]))
        -- set the same object pose as its CoppeliaSim counterpart joint: 
        simIK.setObjectMatrix(ikEnv, ikJoints[i], -1, sim.getObjectMatrix(simJoints[i]))
        -- set its corresponding parent: 
        simIK.setObjectParent(ikEnv, ikJoints[i], parent, true) 
        parent = ikJoints[i]
    end
    -- create the tip dummy in the IK environment:
    ikTip = simIK.createDummy(ikEnv)
    -- set that dummy into the same pose as its CoppeliaSim counterpart: 
    simIK.setObjectMatrix(ikEnv, ikTip, -1, sim.getObjectMatrix(simTip))
    -- attach it to the kinematic chain: 
    simIK.setObjectParent(ikEnv, ikTip, parent, true)
    -- create the target dummy in the IK environment: 
    ikTarget = simIK.createDummy(ikEnv)
    -- set that dummy into the same pose as its CoppeliaSim counterpart: 
    simIK.setObjectMatrix(ikEnv, ikTarget, -1, sim.getObjectMatrix(simTarget))
    -- link the two dummies: 
    simIK.setTargetDummy(ikEnv, ikTip, ikTarget)
    -- create an IK group: 
    ikGroup_undamped = simIK.createGroup(ikEnv)
    -- set its resolution method to undamped: 
    simIK.setGroupCalculation(ikEnv, ikGroup_undamped, simIK.method_pseudo_inverse, 0, 6)
    -- make sure the robot doesn't shake if the target position/orientation wasn't reached: 
    simIK.setGroupFlags(ikEnv, ikGroup_undamped, simIK.group_enabled | 
        simIK.group_ignoremaxsteps | simIK.group_restoreonbadlintol | simIK.group_restoreonbadangtol)
    -- add an IK element to that IK group: 
    local ikElementHandle = simIK.addElement(ikEnv, ikGroup_undamped, ikTip)
    -- specify the base of that IK element: 
    simIK.setElementBase(ikEnv, ikGroup_undamped, ikElementHandle, ikBase)
    -- specify the constraints of that IK element: 
    simIK.setElementConstraints(ikEnv, ikGroup_undamped, ikElementHandle, simIK.constraint_position)
    -- create another IK group: 
    ikGroup_damped = simIK.createGroup(ikEnv)
    -- set its resolution method to damped: 
    simIK.setGroupCalculation(ikEnv, ikGroup_damped, simIK.method_damped_least_squares, 1, 99)
    -- add an IK element to that IK group: 
    local ikElementHandle = simIK.addElement(ikEnv, ikGroup_damped, ikTip)
    -- specify the base of that IK element: 
    simIK.setElementBase(ikEnv, ikGroup_damped, ikElementHandle, ikBase)
    -- specify the constraints of that IK element: 
    simIK.setElementConstraints(ikEnv, ikGroup_damped, ikElementHandle, simIK.constraint_position) 
    
    
    -- Set up key sensing/motion
    manipSphere = sim.getObject('../manipSphere')
    gripper_1 = sim.getObject('../gripper_joint_1')
    gripper_2 = sim.getObject('../gripper_joint_2')
    wrist = sim.getObject('../wrist_joint')
    wrist_bend = sim.getObject('../wrist_bend_joint')
    base_swivel = sim.getObject('../base_swivel_joint')
    arm_base_pivot = sim.getObject('../base_arm_pivot')
    arm_pivot_joint_1 = sim.getObject('../arm_pivot_joint_1')
    arm_pivot_joint_2 = sim.getObject('../arm_pivot_joint_2')
    
    x_step = 0.001
    y_step = 0.001
    z_step = 0.001
    grip_step = 0.0005
    wrist_step = 0.1
    wrist_bend_step = 0.1
    
    prev_pos = sim.getObjectPosition(manipSphere, sim.handle_parent)
    key_press_pending = false
    pending_key = 0
    rerun_solver = false
    
    -- Set up basic biohazard sensing
    num_biohazards = 10
    biohazards = {}
    for b = 1, num_biohazards, 1 do
        local name = "/Biohazard" .. tostring(b)
        biohazards[b] = sim.getObject(name)
        sim.addLog(sim.verbosity_scriptwarnings, "Resolved biohazard path: " .. sim.getObjectAlias(biohazards[b], 1))

    end
    chassis = sim.getObject("..")
    wrist_inner = sim.getObject("../wrist_inner")
    is_grasped = false
    grasped_obj = 0
end

function move_ball(axis, step, dir)
    prev_pos[1] = currentPos[1]
    prev_pos[2] = currentPos[2]
    prev_pos[3] = currentPos[3]
    currentPos[axis] = currentPos[axis] + dir*step
    sim.setObjectPosition(manipSphere, currentPos, sim.handle_parent)
    if run_ik_solver() == false then
        rerun_solver = true
    end
end

function run_ik_solver()
    -- reflect the pose of the target dummy to its counterpart in the IK environment:
    simIK.setObjectMatrix(ikEnv, ikTarget, ikBase, sim.getObjectMatrix(simTarget, simBase)) 
    -- try to solve with the undamped method:
    if simIK.handleGroup(ikEnv, ikGroup_undamped) ~= simIK.result_success then 
        -- the position/orientation could not be reached.
        -- try to solve with the damped method:
        if simIK.handleGroup(ikEnv, ikGroup_damped) ~= simIK.result_success then
            sim.addLog(sim.verbosity_scriptwarnings, "IK solver failed.") 
            sim.addLog(sim.verbosity_scriptwarnings, "Previous position: ")
            sim.addLog(sim.verbosity_scriptwarnings, prev_pos[1])
            sim.addLog(sim.verbosity_scriptwarnings, prev_pos[2])
            sim.addLog(sim.verbosity_scriptwarnings, prev_pos[3])
            sim.setObjectPosition(manipSphere, prev_pos, sim.handle_parent)
            sim.addLog(sim.verbosity_scriptwarnings, "Reset joint positions to previous stable state")
            success = false
        else
            success = true
        end
    else
        success = true
    end
    -- apply the joint values computed in the IK environment to their CoppeliaSim joint counterparts:
    if success then
        for i = 1, #simJoints, 1 do
            sim.setJointTargetPosition(simJoints[i], simIK.getJointPosition(ikEnv, ikJoints[i])) 
        end
    end
    return success
end

function sysCall_actuation()
    if key_press_pending then
        currentPos = sim.getObjectPosition(manipSphere, sim.handle_parent)
        gripPos = sim.getJointPosition(gripper_1)
        wristPos = sim.getJointPosition(wrist)
        wristBendPos = sim.getJointPosition(wrist_bend)
        key_press_pending = false
        local key = pending_key
        if key == 2007 then
            move_ball(1, x_step, 1)
        elseif key == 2008 then
            move_ball(1, x_step, -1)
        elseif key == 2009 then
            move_ball(2, y_step, 1)
        elseif key == 2010 then 
            move_ball(2, y_step, -1)
        elseif key == 61 then
            move_ball(3, z_step, 1)
        elseif key == 45 then
            move_ball(3, z_step, -1)
        elseif key == 105 then
            -- Keeps the object's current world pose while parenting it
            local biohazard = 0
            local found_biohazard = false
            local wrist_pos = sim.getObjectPosition(wrist_inner, sim.handle_world)
            for b = 1, num_biohazards, 1 do
                biohazard_pos = sim.getObjectPosition(biohazards[b], sim.handle_world)
                x_dist = biohazard_pos[1] - wrist_pos[1]
                y_dist = biohazard_pos[2] - wrist_pos[2]
                z_dist = biohazard_pos[3] - wrist_pos[3]
                dist = math.sqrt((x_dist*x_dist + y_dist*y_dist + z_dist*z_dist))
                if dist < 0.2 then
                    biohazard = biohazards[b]
                    found_biohazard = true
                    break
                end
            end
            if found_biohazard then
                sim.setObjectInt32Param(biohazard, sim.shapeintparam_static, 1)
                sim.setObjectInt32Param(biohazard, sim.shapeintparam_respondable, 0)
                sim.setObjectParent(biohazard, wrist_inner, true)
                is_grasped = true
                grasped_obj = biohazard
            else
                sim.addLog(sim.verbosity_scriptwarnings, "Cannot lift biohazard - none in range")
            end
        elseif key == 57 then 
            if gripPos < 0.1 then
                gripPos = gripPos + grip_step
                sim.setJointTargetPosition(gripper_1, gripPos)
                sim.setJointTargetPosition(gripper_2, gripPos)
            else
                sim.addLog(sim.verbosity_scriptwarnings, "Gripper at maximum position")
            end
        elseif key == 48 then
            if is_grasped then
                sim.setObjectInt32Param(grasped_obj, sim.shapeintparam_static, 0)
                sim.setObjectInt32Param(grasped_obj, sim.shapeintparam_respondable, 1)
                sim.setObjectParent(grasped_obj, -1, true)
                sim.resetDynamicObject(grasped_obj)
                is_grasped = true
            end
            if gripPos > -0.1 then
                gripPos = gripPos - grip_step
                sim.setJointTargetPosition(gripper_1, gripPos)
                sim.setJointTargetPosition(gripper_2, gripPos)
            else
                sim.addLog(sim.verbosity_scriptwarnings, "Gripper at minimum position")
            end
        elseif key == 46 then
            wristPos = wristPos + wrist_step
            sim.setJointTargetPosition(wrist, wristPos)
        elseif key == 44 then 
            wristPos = wristPos - wrist_step
            sim.setJointTargetPosition(wrist, wristPos)
        elseif key == 93 then
            wristBendPos = wristBendPos - wrist_bend_step
            sim.setJointTargetPosition(wrist_bend, wristBendPos)
        elseif key == 91 then
            wristBendPos = wristBendPos + wrist_bend_step
            sim.setJointTargetPosition(wrist_bend, wristBendPos)
        elseif key == 104 then
            sim.setJointTargetPosition(base_swivel, -1.5708)
            sim.setJointTargetPosition(arm_base_pivot, 1.5708)
            sim.setJointTargetPosition(arm_pivot_joint_1, -2.0944)
            sim.setJointTargetPosition(arm_pivot_joint_2, 1.0472)
            sim.setJointTargetPosition(wrist, 1.5708)
            sim.setJointTargetPosition(wrist_bend, 0)
            local spherePos = {0, 0.42868, 0.3645}
            sim.setObjectPosition(manipSphere, spherePos, sim.handle_parent)
            
        elseif key == 103 then
            if not is_grasped then
                local chassis_pos = sim.getObjectPosition(chassis, sim.handle_world)
                local min_dist = 1000
                local closest = 0
                local bio_pos = {0, 0, 0}
                for b = 1, num_biohazards, 1 do
                    biohazard_pos = sim.getObjectPosition(biohazards[b], sim.handle_world)
                    x_dist = biohazard_pos[1] - chassis_pos[1]
                    y_dist = biohazard_pos[2] - chassis_pos[2]
                    z_dist = biohazard_pos[3] - chassis_pos[3]
                    dist = math.sqrt((x_dist*x_dist + y_dist*y_dist + z_dist*z_dist))
                    sim.addLog(sim.verbosity_scriptwarnings, dist)
                    if dist < min_dist then
                        min_dist = dist
                        closest = b
                        bio_pos[1] = biohazard_pos[1]
                        bio_pos[2] = biohazard_pos[2]
                        bio_pos[3] = biohazard_pos[3]
                    end
                end
                sim.addLog(sim.verbosity_scriptwarnings, closest)
                sim.addLog(sim.verbosity_scriptwarnings, bio_pos[1])
                sim.addLog(sim.verbosity_scriptwarnings, bio_pos[2])
                sim.addLog(sim.verbosity_scriptwarnings, bio_pos[3])
                local dx = bio_pos[1] - chassis_pos[1]
                local dy = bio_pos[2] - chassis_pos[2]
                local dist_xy = math.sqrt(dx*dx + dy*dy)

                -- Stop 0.4m short of the cylinder along the exact approach angle
                local offset = 0.4
                local target_pos = {
                    bio_pos[1] - (dx / dist_xy) * offset,
                    bio_pos[2] - (dy / dist_xy) * offset,
                    bio_pos[3] + 0.2
                }
                prev_pos[1] = currentPos[1]
                prev_pos[2] = currentPos[2]
                prev_pos[3] = currentPos[3]
                sim.setObjectPosition(manipSphere, target_pos, sim.handle_world)
                if run_ik_solver() == false then
                    rerun_solver = true
                end
            else
                sim.setJointTargetPosition(base_swivel, -1.5708)
                sim.setJointTargetPosition(arm_base_pivot, 0.122173)
                sim.setJointTargetPosition(arm_pivot_joint_1, -0.17453)
                sim.setJointTargetPosition(arm_pivot_joint_2, 1.0472)
                sim.setJointTargetPosition(wrist, 0)
                sim.setJointTargetPosition(wrist_bend, -1.13446)
                local spherePos = {0, 0.42868, 0.3645}
                sim.setObjectPosition(manipSphere, spherePos, sim.handle_parent)
            end
        end
    elseif rerun_solver then
        sim.addLog(sim.verbosity_scriptwarnings, "Rerunning solver.")
        run_ik_solver()
        rerun_solver = false
    end
    
end

function sysCall_sensing()
    -- put your sensing code here
    --local msg, aux = sim.getSimulatorMessage()
    --if not key_press_pending then
    --    if msg ~= -1 then
    --        if msg == sim.message_keypress then
    --            pending_key = aux[1]
    --            key_press_pending = true
    --        end
    --    end
    --end
    --while msg ~= -1 do
    --    msg, aux = sim.getSimulatorMessage()
    --end
end

function sysCall_msg(event)
    if event.id == 'keypress' and not key_press_pending then
        pending_key = event.data.key
        key_press_pending = true
    end
end



function sysCall_cleanup()
    -- erase the IK environment: 
    simIK.eraseEnvironment(ikEnv) 
end
