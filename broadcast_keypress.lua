function sysCall_init()
    sim = require('sim')
end

function sysCall_sensing()
    local msg, aux = sim.getSimulatorMessage()
    while msg ~= -1 do
        if msg == sim.message_keypress then
            sim.broadcastMsg({id = 'keypress', data = {key = aux[1], mods = aux[2]}})
        end
        msg, aux = sim.getSimulatorMessage()
    end
end
