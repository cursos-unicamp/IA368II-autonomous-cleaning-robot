-- ============================================================================
-- SAM <-> ROS 2 (IA368). Script de simulación del modelo /Sam en CoppeliaSim 4.10.
-- Reemplaza el script principal del modelo del profesor, que ponía las ruedas a 0
-- en cada paso y abría el remote API antiguo en el puerto 23000 (el del ZMQ).
-- Lo instala tools/build_scene.py; no editar dentro de la escena: editar aquí y
-- volver a generar la escena.
--
--   sub  /sam/cmd_vel              geometry_msgs/Twist   (v, w); 0.5 s sin orden = parar
--   pub  /sam/odom                 nav_msgs/Odometry     odometría de las ruedas (deriva como un robot real)
--   pub  /sam/odom_groundtruth     nav_msgs/Odometry     pose real (sólo para evaluar)
--   pub  /sam/scan                 sensor_msgs/LaserScan fastHokuyo: 2 sensores de 120° = 240°, 0.05–5 m
--   tf   odom -> base_footprint, base_footprint -> laser
--
-- Todos los sellos de tiempo son de la SIMULACIÓN. simROS2 no trae rosgraph_msgs/Clock:
-- el nodo sam_coppelia/clock_relay publica /clock con el sello de /sam/odom.
-- base_footprint = punto medio del eje de las ruedas, sobre el piso.
-- ============================================================================
sim = require 'sim'
simROS2 = require 'simROS2'

local WHEEL_R = 0.0975        -- radio de la rueda (m), medido en la escena
local WHEEL_SEP = 0.331       -- distancia entre ruedas (m)
local WHEEL_MAX = 2 * math.pi -- rad/s, límite de los motores del modelo (~0.61 m/s)
local CMD_TIMEOUT = 0.5       -- s de simulación
local SCAN_N = 683            -- rayos del LaserScan (≈ 0.35°, como los 684 puntos del fastHokuyo)
local SCAN_MAX = 5.0          -- alcance de los sensores de visión del Hokuyo
local SCAN_MIN = 0.05

local function stampNow() return simROS2.timeFromFloat(sim.getSimulationTime()) end

local function yawQuat(yaw) return {x = 0, y = 0, z = math.sin(yaw / 2), w = math.cos(yaw / 2)} end

-- covarianza fija de 36 valores (nav_msgs/Odometry exige el tamaño exacto)
local function cov(d)
    local c = {}
    for i = 1, 36 do c[i] = 0 end
    c[1], c[8], c[15], c[22], c[29], c[36] = d[1], d[2], d[3], d[4], d[5], d[6]
    return c
end
local COV_POSE = cov({0.01, 0.01, 1e6, 1e6, 1e6, 0.02})
local COV_TWIST = cov({0.005, 1e6, 1e6, 1e6, 1e6, 0.01})

local function init()
    -- en 4.10 '.' es el propio objeto script: el robot es su padre (/Sam)
    robot = sim.getObjectParent(sim.getObject('.'))
    local function child(path) return sim.getObject(path, {proxy = robot}) end
    motorL = child('./leftMotor')
    motorR = child('./rightMotor')
    laserRef = child('./fastHokuyo_ROS')
    lidars = {child('./fastHokuyo_ROS/sensor1'), child('./fastHokuyo_ROS/sensor2')}
    -- El Hokuyo está dentro de la carcasa de la base: sin esto sólo ve a SAM (todo a ~2 cm).
    -- Los sensores renderizan "todo menos el árbol de SAM".
    local world = sim.createCollection(0)
    sim.addItemToCollection(world, sim.handle_all, -1, 0)
    sim.addItemToCollection(world, sim.handle_tree, robot, 1)
    for _, h in ipairs(lidars) do sim.setObjectInt32Param(h, sim.visionintparam_entity_to_render, world) end

    -- base_footprint en el marco del robot: punto medio del eje, a la altura del piso
    local pl = sim.getObjectPosition(motorL, robot)
    local pr = sim.getObjectPosition(motorR, robot)
    local z0 = sim.getObjectPosition(robot, sim.handle_world)[3]
    fp = {(pl[1] + pr[1]) / 2, (pl[2] + pr[2]) / 2, -z0}
    local lp = sim.getObjectPosition(laserRef, robot)
    laserOffset = {lp[1] - fp[1], lp[2] - fp[2], lp[3] - fp[3]}

    -- odometría integrada desde las ruedas
    ox, oy, oth = 0, 0, 0
    cmdV, cmdW, lastCmd = 0, 0, -1

    angMin, angMax = -2 * math.pi / 3, 2 * math.pi / 3
    angInc = (angMax - angMin) / (SCAN_N - 1)

    subCmd = simROS2.createSubscription('/sam/cmd_vel', 'geometry_msgs/msg/Twist', 'onCmdVel')
    pubOdom = simROS2.createPublisher('/sam/odom', 'nav_msgs/msg/Odometry')
    pubGt = simROS2.createPublisher('/sam/odom_groundtruth', 'nav_msgs/msg/Odometry')
    pubScan = simROS2.createPublisher('/sam/scan', 'sensor_msgs/msg/LaserScan')
    sim.addLog(sim.verbosity_infos, string.format('[SAM ROS2] listo: rueda r=%.4f, eje=%.3f, footprint=(%.3f, %.3f)', WHEEL_R, WHEEL_SEP, fp[1], fp[2]))
end

function sysCall_init()
    local ok, err = pcall(init)
    if not ok then sim.addLog(sim.verbosity_errors, '[SAM ROS2] init: ' .. tostring(err)) end
end

function onCmdVel(msg)
    cmdV, cmdW = msg.linear.x, msg.angular.z
    lastCmd = sim.getSimulationTime()
end

function sysCall_actuation()
    if not motorL then return end
    local v, w = cmdV, cmdW
    if lastCmd < 0 or sim.getSimulationTime() - lastCmd > CMD_TIMEOUT then v, w = 0, 0 end
    local wl = (v - w * WHEEL_SEP / 2) / WHEEL_R
    local wr = (v + w * WHEEL_SEP / 2) / WHEEL_R
    local k = math.max(math.abs(wl), math.abs(wr)) / WHEEL_MAX
    if k > 1 then wl, wr = wl / k, wr / k end   -- satura sin cambiar la curvatura
    sim.setJointTargetVelocity(motorL, wl)
    sim.setJointTargetVelocity(motorR, wr)
end

local function odomMsg(stamp, frame, x, y, yaw, v, w)
    return {
        header = {stamp = stamp, frame_id = frame},
        child_frame_id = 'base_footprint',
        pose = {pose = {position = {x = x, y = y, z = 0}, orientation = yawQuat(yaw)}, covariance = COV_POSE},
        twist = {twist = {linear = {x = v, y = 0, z = 0}, angular = {x = 0, y = 0, z = w}}, covariance = COV_TWIST},
    }
end

local function buildScan(stamp)
    local ranges = {}
    for i = 1, SCAN_N do ranges[i] = math.huge end
    for _, h in ipairs(lidars) do
        -- 2º paquete = puntos del filtro del sensor (coordinatesFromWorkImg): nx, ny, (x, y, z, d)*
        local res, _, pts = sim.readVisionSensor(h)
        if pts and #pts > 2 then
            local m = sim.getObjectMatrix(h, laserRef)
            local n = math.floor((#pts - 2) / 4)
            for i = 0, n - 1 do
                local b = 3 + 4 * i
                if pts[b + 3] < SCAN_MAX * 0.999 then
                    local p = sim.multiplyVector(m, {pts[b], pts[b + 1], pts[b + 2]})
                    local r = math.sqrt(p[1] * p[1] + p[2] * p[2])
                    local a = math.atan2(p[2], p[1])
                    local k = math.floor((a - angMin) / angInc + 0.5) + 1
                    if k >= 1 and k <= SCAN_N and r >= SCAN_MIN and r < ranges[k] then ranges[k] = r end
                end
            end
        end
    end
    return {
        header = {stamp = stamp, frame_id = 'laser'},
        angle_min = angMin, angle_max = angMax, angle_increment = angInc,
        time_increment = 0, scan_time = sim.getSimulationTimeStep(),
        range_min = SCAN_MIN, range_max = SCAN_MAX, ranges = ranges, intensities = {},
    }
end

local function sensing()
    if not motorL then return end
    local dt = sim.getSimulationTimeStep()
    local wl = sim.getJointVelocity(motorL)
    local wr = sim.getJointVelocity(motorR)
    local v = WHEEL_R * (wl + wr) / 2
    local w = WHEEL_R * (wr - wl) / WHEEL_SEP
    local mid = oth + w * dt / 2
    ox = ox + v * math.cos(mid) * dt
    oy = oy + v * math.sin(mid) * dt
    oth = oth + w * dt

    local stamp = stampNow()
    simROS2.publish(pubOdom, odomMsg(stamp, 'odom', ox, oy, oth, v, w))

    -- pose real del base_footprint en el mundo (frame "world" de CoppeliaSim)
    local m = sim.getObjectMatrix(robot, sim.handle_world)
    local p = sim.multiplyVector(m, fp)
    local yaw = math.atan2(m[5], m[1])
    simROS2.publish(pubGt, odomMsg(stamp, 'world', p[1], p[2], yaw, v, w))

    simROS2.sendTransforms({
        {header = {stamp = stamp, frame_id = 'odom'}, child_frame_id = 'base_footprint',
         transform = {translation = {x = ox, y = oy, z = 0}, rotation = yawQuat(oth)}},
        {header = {stamp = stamp, frame_id = 'base_footprint'}, child_frame_id = 'laser',
         transform = {translation = {x = laserOffset[1], y = laserOffset[2], z = laserOffset[3]}, rotation = yawQuat(0)}},
    })
    simROS2.publish(pubScan, buildScan(stamp))
end

-- Un error dentro de un script de simulación pausa CoppeliaSim sin decir nada en la terminal:
-- lo capturamos y lo escribimos en el log (una vez por mensaje distinto).
local lastErr = nil
function sysCall_sensing()
    local ok, err = pcall(sensing)
    if not ok and err ~= lastErr then
        lastErr = err
        sim.addLog(sim.verbosity_errors, '[SAM ROS2] ' .. tostring(err))
    end
end

function sysCall_cleanup()
    if subCmd then simROS2.shutdownSubscription(subCmd) end
    for _, p in ipairs({pubOdom, pubGt, pubScan}) do if p then simROS2.shutdownPublisher(p) end end
end
