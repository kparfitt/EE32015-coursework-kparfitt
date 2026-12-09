function sysCall_init()
    sim = require('sim')
    -- Get segment joints
    joints_per_side = 5
    leftJoints = {}
    rightJoints = {}
    for j = 1, joints_per_side, 1 do
        leftname = "../left_wheel_" .. tostring(j)
        leftname = leftname .. "_joint"
        rightname = "../right_wheel_" .. tostring(j)
        rightname = rightname .. "_joint"
        leftJoints[j] = sim.getObject(leftname)
        rightJoints[j] = sim.getObject(rightname)
    end
    -- Set up key press system
    y_vel_step = 0.2
    y_vel_limit_max = 1.6
    y_vel_limit = 1.6
    r_vel_step = 0.1
    r_vel_limit_max = 1
    r_vel_limit = 1
    key_press_pending = false
    pending_key = 0
    overwrite_joint_speed = false
    
    current_speed_left = 0
    current_speed_right = 0
    
    
    -- Get proximity sensors
    sens_fl = sim.getObject('../proximitySensorFrontLeft')
    sens_fr = sim.getObject('../proximitySensorFrontRight')
    sens_rr = sim.getObject('../proximitySensorRear')
    
end

function sysCall_actuation()
    if overwrite_joint_speed then
        overwrite_joint_speed = false
        for j = 1, joints_per_side, 1 do
            sim.setJointTargetVelocity(leftJoints[j], new_speed_left)
            sim.setJointTargetVelocity(rightJoints[j], new_speed_right)
        end
        current_speed_left = new_speed_left
        current_speed_right = new_speed_right
    elseif key_press_pending then
        key_press_pending = false
        local key_valid = true
        local is_now_turning = false
        local key = pending_key
        if key == 119 then
            new_speed_left = current_speed_left - y_vel_step
            new_speed_right = current_speed_right - y_vel_step
        elseif key == 97 then
            new_speed_left = current_speed_left + r_vel_step
            new_speed_right = current_speed_right - r_vel_step
            if new_speed_left ~= new_speed_right then
                is_now_turning = true
            end
        elseif key == 115 then
            new_speed_left = current_speed_left + y_vel_step
            new_speed_right = current_speed_right + y_vel_step
        elseif key == 100 then 
            new_speed_left = current_speed_left - r_vel_step
            new_speed_right = current_speed_right + r_vel_step
            if new_speed_left ~= new_speed_right then
                is_now_turning = true
            end
        else
            key_valid = false
        end
        if key_valid then
            if math.abs(new_speed_left) <= y_vel_limit and
            math.abs(new_speed_right) <= y_vel_limit and
            math.abs(new_speed_left - new_speed_right) <= r_vel_limit then
                for j = 1, joints_per_side, 1 do
                    sim.setJointTargetVelocity(leftJoints[j], new_speed_left)
                    sim.setJointTargetVelocity(rightJoints[j], new_speed_right)
                end
                current_speed_left = new_speed_left
                current_speed_right = new_speed_right
            else
                sim.addLog(sim.verbosity_scriptwarnings, "Robot at max speed")
            end
        end
    end
end

function sysCall_sensing()
    local detected_fr, distance_fr = sim.readProximitySensor(sens_fr)
    local detected_fl, distance_fl = sim.readProximitySensor(sens_fl)
    local detected_rr, distance_rr = sim.readProximitySensor(sens_rr)
    mult = 1
    min_dist = 100
    if detected_fr > 0 then
        mult = 0.8
        min_dist = distance_fr
    end
    if detected_fl > 0 then
        mult = mult*0.8
        min_dist = math.min(min_dist, distance_fl)
    end
    if detected_rr > 0 then
        mult = mult*0.8
        min_dist = math.min(min_dist, distance_rr)
    end
    if min_dist < 0.2 then
        new_y_vel_limit = y_vel_step
    else
        new_y_vel_limit = y_vel_limit_max*mult
    end
    if new_y_vel_limit < y_vel_limit then
        err_string = "Speed limit reduced to " .. tostring(new_y_vel_limit)
        sim.addLog(sim.verbosity_scriptwarnings, err_string)
        abs_left = math.abs(current_speed_left)
        abs_right = math.abs(current_speed_right)
        if new_y_vel_limit < abs_left then
            new_speed_left = current_speed_left/abs_left*new_y_vel_limit
            overwrite_joint_speed = true
        end
        if new_y_vel_limit < abs_right then
            new_speed_right = current_speed_right/abs_right*new_y_vel_limit
            overwrite_joint_speed = true
        end
        y_vel_limit = new_y_vel_limit
    elseif mult == 1 and y_vel_limit ~= y_vel_limit_max then
        y_vel_limit = y_vel_limit_max
        sim.addLog(sim.verbosity_scriptwarnings, "Speed limit set to max")
    end
            
end

function sysCall_msg(event)
    if event.id == 'keypress' and not key_press_pending then
        pending_key = event.data.key
        key_press_pending = true
    end
end


function sysCall_cleanup()
    -- do some clean-up here
end

-- See the user manual or the available code snippets for additional callback functions and details
