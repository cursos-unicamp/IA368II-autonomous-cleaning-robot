-- ============================================================================
-- Piso sucio de la casa (IA368, tarea 6). Script de simulación suelto en la escena (/dirt_view).
-- Lo instala tools/build_scene.py; no editar dentro de la escena.
--
--   sub  /sam/dirt/tiles_xy   std_msgs/String   "tile x1 y1 x2 y2 ..." (frame world): las baldosas
--                                               SUCIAS; lo publica sam_coppelia/dirt_floor
--
-- Con cada mensaje distinto del anterior arma UNA malla (2 triángulos por baldosa) marrón, 3 mm sobre el
-- piso, y reemplaza la anterior: al limpiar, la baldosa desaparece. La malla no es respondable, ni
-- colisionable ni medible (el láser y los ultrasonidos no la ven); la cámara de SAM sí.
-- ============================================================================
sim = require 'sim'
simROS2 = require 'simROS2'

local Z = 0.003
local COLORS = {{0.40, 0.27, 0.14}, {0.33, 0.22, 0.12}}   -- dos tonos en damero (se ven las baldosas)

local function init()
    shapes = {}
    pending, last = nil, nil
    sub = simROS2.createSubscription('/sam/dirt/tiles_xy', 'std_msgs/msg/String', 'onTiles')
end

function sysCall_init()
    local ok, err = pcall(init)
    if not ok then sim.addLog(sim.verbosity_errors, '[dirt_view] init: ' .. tostring(err)) end
end

function onTiles(msg)
    if msg.data ~= last then pending = msg.data end
end

local function clear()
    for _, h in ipairs(shapes) do
        if sim.isHandle(h) then sim.removeObjects({h}) end
    end
    shapes = {}
end

local function build(data)
    local nums = {}
    for v in string.gmatch(data, '%S+') do nums[#nums + 1] = tonumber(v) end
    local s = nums[1] or 0.3
    local h = s / 2 - 0.004            -- una rendija entre baldosas
    local verts, idx = {{}, {}}, {{}, {}}
    for i = 2, #nums - 1, 2 do
        local x, y = nums[i], nums[i + 1]
        local k = (math.floor(x / s) + math.floor(y / s)) % 2 + 1
        local v, f = verts[k], idx[k]
        local n = #v / 3
        for _, c in ipairs({{x - h, y - h}, {x + h, y - h}, {x + h, y + h}, {x - h, y + h}}) do
            v[#v + 1], v[#v + 2], v[#v + 3] = c[1], c[2], Z
        end
        for _, t in ipairs({n, n + 1, n + 2, n, n + 2, n + 3}) do f[#f + 1] = t end
    end
    clear()
    for k = 1, 2 do
        if #idx[k] > 0 then
            local sh = sim.createMeshShape(0, 0, verts[k], idx[k])
            sim.setObjectAlias(sh, 'piso_sucio')
            sim.setShapeColor(sh, nil, sim.colorcomponent_ambient_diffuse, COLORS[k])
            sim.setObjectInt32Param(sh, sim.shapeintparam_static, 1)
            sim.setObjectInt32Param(sh, sim.shapeintparam_respondable, 0)
            -- sólo visible: ni colisión, ni distancia, ni sensores de proximidad
            pcall(sim.setObjectSpecialProperty, sh, 0)
            shapes[#shapes + 1] = sh
        end
    end
end

local lastErr = nil
function sysCall_sensing()
    if not pending then return end
    local data = pending
    pending = nil
    local ok, err = pcall(build, data)
    if ok then
        last = data
    elseif err ~= lastErr then
        lastErr = err
        sim.addLog(sim.verbosity_errors, '[dirt_view] ' .. tostring(err))
    end
end

function sysCall_cleanup()
    clear()
    if sub then simROS2.shutdownSubscription(sub) end
end
