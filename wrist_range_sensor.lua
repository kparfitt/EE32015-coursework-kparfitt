function sysCall_init()
    sim = require('sim')
    simUI = require('simUI')
    sensor = sim.getObject('../wrist_range')
    g1_sensor = sim.getObject('../gripper_1_range')
    g2_sensor = sim.getObject('../gripper_2_range')
    
    xml = [[
    <ui title="Range Sensor"
    closeable="false"
    resizable="false"
    placement="relative"
    position="100,100">
    <label id="1"
    text="Distance: --m"/>
    <label id="2"
    text="Balanced"/>
    </ui>
    ]]
    
    ui = simUI.create(xml)

    -- do some initialization here
end

function sysCall_actuation()
    -- put your actuation code here
end

function sysCall_sensing()
    local detected, distance = sim.readProximitySensor(sensor)
    if detected > 0 then
        simUI.setLabelText(ui, 1, string.format("Obstacle Distance: %.3f m", distance))
    else
        simUI.setLabelText(ui, 1, "Obstacle Distance: --m")
    end
    
    local g1_detected, g1_distance = sim.readProximitySensor(g1_sensor)
    local g2_detected, g2_distance = sim.readProximitySensor(g2_sensor)
    if g1_detected > 0 and g2_detected <= 0 then
        simUI.setLabelText(ui, 2, "Obstacle closer to gripper 1")
    elseif g2_detected > 0 and g1_detected <= 0 then
        simUI.setLabelText(ui, 2, "Obstacle closer to gripper 2")
    elseif g1_detected > 0 then
        sub = g1_distance - g2_distance
        sub_abs = math.abs(sub)
        if sub_abs < 0.01 then
            simUI.setLabelText(ui, 2, "Balanced")
        elseif g1_distance > g2_distance then
            simUI.setLabelText(ui, 2, "Obstacle closer to gripper 1")
        else
            simUI.setLabelText(ui, 2, "Obstacle closer to gripper 2")
        end
    else
        simUI.setLabelText(ui, 2, "Obstacle not detected by grippers")
    end
    
end

function sysCall_cleanup()
    simUI.destroy(ui)
end

-- See the user manual or the available code snippets for additional callback functions and details
