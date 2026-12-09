function sysCall_init()
    sim = require('sim')
    current_t = 0
    used_t = 0
    t_step = 0.1
    a = 0.5
    b = 0.68
    sphere = sim.getObject('..')
    z = 0.1
    dist_from_robot = 0
    its = (math.pi*2/t_step)*9*10*5
    done = 0
    file = io.open("output_data.txt", "w")
    wait_for_sensor_data = false
    skip_log = false
    simUI = require('simUI')
    
    xml = [[
    <ui title="Progress"
    closeable="false"
    resizable="false"
    placement="relative"
    position="200,200">
    <label id="1"
    text="Progress: --/--"/>
    </ui>
    ]]
    
    ui = simUI.create(xml)
    
    -- Get proximity sensors
    sens_fl = sim.getObject('/chassis/proximitySensorFrontLeft')
    sens_fr = sim.getObject('/chassis/proximitySensorFrontRight')
    sens_rr = sim.getObject('/chassis/proximitySensorRear')
    
end

function sysCall_actuation()
    -- put your actuation code here
    if done < its then
        if current_t < 2*math.pi then
            local x = a*math.cos(current_t)
            local y = b*math.sin(current_t)
            local sphere_pos = {x, y, z}
            sim.setObjectPosition(sphere, sphere_pos, sim.handle_world)
            used_t = current_t
            current_t = current_t + t_step
            skip_log = false
        elseif dist_from_robot < 0.8 then
            current_t = 0
            a = a + 0.02
            b = b + 0.02
            dist_from_robot = dist_from_robot + 0.02
            skip_log = true
        elseif z < 1.0 then
            current_t = 0
            a = 0.5
            b = 0.68
            dist_from_robot = 0
            z = z + 0.1
            skip_log = true
        end
        done = done + 1
        prog = (done/its) * 100
        simUI.setLabelText(ui, 1, string.format("Progress: %.1f %%", prog))
    end
end

function sysCall_sensing()
    if not skip_log then
        local a_b = tostring(a) .. ", "
        a_b = a_b .. tostring(b)
        local angle_deg = math.floor((used_t/math.pi)*180)
        local z_str = ", " .. tostring(z)
        a_b = a_b .. z_str
        local deg_str = ", " .. tostring(angle_deg)
        local append_str = a_b .. deg_str
        
        local detected_fr, distance_fr = sim.readProximitySensor(sens_fr)
        local detected_fl, distance_fl = sim.readProximitySensor(sens_fl)
        local detected_rr, distance_rr = sim.readProximitySensor(sens_rr)
        
        if detected_fr + detected_fl + detected_rr > 0 then
            append_str = append_str .. ", 1\n"
        else
            append_str = append_str .. ", 0\n"
        end
        file:write(append_str)
    end
end

function sysCall_cleanup()
    -- do some clean-up here
    file:close()
end

-- See the user manual or the available code snippets for additional callback functions and details
