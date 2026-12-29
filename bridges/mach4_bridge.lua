-- OpenEdgeTrace UDP Bridge for Mach4 (Port 5055)
-- Load via Mach4 Screen Load Script or module coroutine.

local socket = require("socket")
local udp = assert(socket.udp())
assert(udp:setsockname("127.0.0.1", 5055))
udp:settimeout(0)

local inst = mc.mcGetInstance()

function OpenEdgeTrace_Poll()
    local data, ip, port = udp:receivefrom()
    if data then
        if string.find(data, '"cmd":"jog"') then
            local vx = tonumber(string.match(data, '"vx":([%-%.%d]+)')) or 0.0
            local vy = tonumber(string.match(data, '"vy":([%-%.%d]+)')) or 0.0

            if math.abs(vx) > 0.05 then
                local dirX = (vx > 0) and mc.MC_JOG_POS or mc.MC_JOG_NEG
                mc.mcJogVelocityStart(inst, mc.X_AXIS, dirX)
                mc.mcJogSetRate(inst, mc.X_AXIS, math.min(100, math.abs(vx) * 2))
            else
                mc.mcJogVelocityStop(inst, mc.X_AXIS)
            end

            if math.abs(vy) > 0.05 then
                local dirY = (vy > 0) and mc.MC_JOG_POS or mc.MC_JOG_NEG
                mc.mcJogVelocityStart(inst, mc.Y_AXIS, dirY)
                mc.mcJogSetRate(inst, mc.Y_AXIS, math.min(100, math.abs(vy) * 2))
            else
                mc.mcJogVelocityStop(inst, mc.Y_AXIS)
            end

        elseif string.find(data, '"cmd":"stop"') then
            mc.mcJogVelocityStop(inst, mc.X_AXIS)
            mc.mcJogVelocityStop(inst, mc.Y_AXIS)
        end

        local x = mc.mcAxisGetPos(inst, mc.X_AXIS)
        local y = mc.mcAxisGetPos(inst, mc.Y_AXIS)
        local reply = string.format('{"x":%.4f,"y":%.4f,"state":"Ready"}', x, y)
        udp:sendto(reply, ip, port)
    end
end
