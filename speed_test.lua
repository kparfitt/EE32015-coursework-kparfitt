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
	
	-- Get proximity sensors
	sens_fl = sim.getObject('../proximitySensorFrontLeft')
	sens_fr = sim.getObject('../proximitySensorFrontRight')
	sens_rr = sim.getObject('../proximitySensorRear')
	
	-- Set max speeds
	y_vel_step = 0.2
	y_vel_limit_max = 1.6
	y_vel_limit = 1.6
	overwrite_joint_speed = true
    new_speed_left = y_vel_limit
    new_speed_right = y_vel_limit
    mult = 1
	
	-- Open speed log file
	file = io.open("speed_data.txt", "w")
	
end

function sysCall_actuation()
	if overwrite_joint_speed then
		overwrite_joint_speed = false
		for j = 1, joints_per_side, 1 do
			sim.setJointTargetVelocity(leftJoints[j], -new_speed_left)
			sim.setJointTargetVelocity(rightJoints[j], -new_speed_right)
		end
	end
    local simTime = sim.getSimulationTime()
	local vel = sim.getJointVelocity(leftJoints[1])
    local vel2 = sim.getJointVelocity(rightJoints[2])
	local speed_str = tostring(vel) .. ", "
    speed_str = speed_str .. tostring(simTime)
    speed_str = speed_str .. ", "
    speed_str = speed_str .. tostring(vel2)
    speed_str = speed_str .. ", "
    speed_str = speed_str .. tostring(y_vel_limit)
    speed_str = speed_str .. "\n"
	file:write(speed_str)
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
		new_speed_left = new_y_vel_limit
		new_speed_right = new_y_vel_limit
		overwrite_joint_speed = true
		y_vel_limit = new_y_vel_limit
	elseif new_y_vel_limit > y_vel_limit and y_vel_limit ~= y_vel_limit_max then
		new_speed_left = new_y_vel_limit
		new_speed_right = new_y_vel_limit
		overwrite_joint_speed = true
		y_vel_limit = new_y_vel_limit
        err_string = "Speed limit increased to " .. tostring(new_y_vel_limit)
		sim.addLog(sim.verbosity_scriptwarnings, err_string)
	end
end

function sysCall_cleanup()
    -- do some clean-up here
    file:close()
end
