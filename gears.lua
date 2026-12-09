-- gears.lua -- Legal gears model, chunked architecture. Pure Lua (5.1 to 5.5, LuaJIT).
--
--   lua gears.lua [seed] [steps]     headless race, prints the scoreboard
--   require("gears")                 used by main.lua (LOVE)
--
-- Architecture: 8 all-to-all chunks of 1,000 gears (500 turning each way), one bridge gear
-- per link, continuous Gaussian legality, no friction, no drive. Signals are plugged in as
-- gears held at the signal's speed; wheel speed is read from the motor chunk's carrier.
-- Nothing is trained.
--
-- Gears in a chunk that share a carrier move identically, so each chunk is tracked as two
-- values (forward and backward pitch-line speed), each standing for 500 gears.

local G = {}

-- model constants
G.A    = 1.0          -- coupling per pair of gears
G.SIG  = 0.25         -- legality width (pitch-line speed)
G.F0   = 5.0          -- base carrier speed
G.NH   = 500          -- gears per direction in a chunk (chunk = 2 * NH = 1,000 gears)
G.AMP  = 0.6 * G.SIG  -- speed offset of a full sensor reading

-- chunks: food L/R, hazard L/R, gate L/R, motor L/R
G.CH = { "FL", "FR", "HL", "HR", "GL", "GR", "ML", "MR" }
local IDX = {}
for i, name in ipairs(G.CH) do IDX[name] = i end
G.IDX = IDX
-- one bridge gear per link: food crosses over through a gate, hazard goes straight
G.BR = { { IDX.FL, IDX.GL }, { IDX.GL, IDX.MR }, { IDX.FR, IDX.GR },
         { IDX.GR, IDX.ML }, { IDX.HL, IDX.ML }, { IDX.HR, IDX.MR } }

local exp, floor, sqrt, log, cos, sin, pi = math.exp, math.floor, math.sqrt, math.log, math.cos, math.sin, math.pi

local function legal(m) return exp(-m * m / (G.SIG * G.SIG)) end
G.legal = legal

-- A network: cp/cm = forward/backward speed of each chunk, ub = bridge gears,
-- held = plugged-in gears {chunk, speed} (4 sensors, optionally 2 hunger gears).
function G.newNet(hungerGears)
  local n = { cp = {}, cm = {}, ub = {}, held = {}, f = {} }
  for k = 1, #G.CH do n.cp[k] = G.F0; n.cm[k] = -G.F0 end
  for b = 1, #G.BR do n.ub[b] = G.F0 end
  n.held[1] = { IDX.FL, G.F0 }; n.held[2] = { IDX.FR, G.F0 }
  n.held[3] = { IDX.HL, G.F0 }; n.held[4] = { IDX.HR, G.F0 }
  if hungerGears then n.held[5] = { IDX.GL, G.F0 }; n.held[6] = { IDX.GR, G.F0 } end
  return n
end

-- Advance a network by time T.
-- Runner equation for every gear i:  I_i dw_i/dt = -r_i * sum_j A * L_ij * m_ij,
-- m_ij = r_i w_i + r_j w_j,  L_ij = exp(-m_ij^2 / sigma^2).
-- Inside a chunk the two directions pull together about 1,000 times faster than a bridge
-- passes signal, so that fast part is advanced with its exact exponential and the slow
-- part with small steps.
function G.stepNet(n, T, dt)
  dt = dt or 0.02
  local A, NH = G.A, G.NH
  local lam = 2 * A * NH
  local E = exp(-lam * dt)
  local cp, cm, ub, held, f = n.cp, n.cm, n.ub, n.held, n.f
  local nch, nbr = #G.CH, #G.BR
  for _ = 1, floor(T / dt + 0.5) do
    for k = 1, nch do f[k] = 0 end
    -- pull of each bridge gear and plugged-in gear on the backward gears of its chunk
    for b = 1, nbr do
      local u = ub[b]
      for j = 1, 2 do
        local k = G.BR[b][j]
        local m = u + cm[k]
        f[k] = f[k] - A * legal(m) * m
      end
    end
    for h = 1, #held do
      local k = held[h][1]
      local m = held[h][2] + cm[k]
      f[k] = f[k] - A * legal(m) * m
    end
    -- chunk update: s = internal mismatch (fast), d = carrier (slow)
    for k = 1, nch do
      local s, d = cp[k] + cm[k], cp[k] - cm[k]
      s = s * E + (f[k] / lam) * (1 - E)
      d = d - f[k] * dt
      cp[k] = (s + d) / 2; cm[k] = (s - d) / 2
    end
    -- bridge gears: each is pulled by the 500 backward gears of both its chunks
    for b = 1, nbr do
      local sl, sw = 0, 0
      for j = 1, 2 do
        local k = G.BR[b][j]
        local l = legal(ub[b] + cm[k])
        sl = sl + l; sw = sw + l * cm[k]
      end
      if sl > 1e-12 then
        local target = -sw / sl
        ub[b] = target + (ub[b] - target) * exp(-A * NH * sl * dt)
      end
    end
  end
end

-- ---------------------------------------------------------------- world and race

G.L, G.NFOOD, G.NHAZ, G.RHAZ = 100, 8, 5, 7        -- world size, food items, hazards, hazard radius
G.V0, G.GAIN, G.WID, G.TG = 0.6, 1.2, 1.5, 2.0      -- cruise speed, wheel gain, wheel base, gear time per step
G.HUNGER_RATE, G.STEPS = 0.003, 2500
G.CONTROLLERS = { "none", "plain", "gears", "hunger" }
G.LABEL = { none = "no sensing", plain = "plain sums", gears = "gears", hunger = "gears + hunger gear" }

-- small portable random generator, so LOVE and plain Lua run the same race for a seed
local function newRng(seed)
  local s = floor(seed) % 2147483647
  if s <= 0 then s = s + 2147483646 end
  local r = {}
  function r.uniform() s = (s * 16807) % 2147483647; return s / 2147483647 end
  function r.normal() return sqrt(-2 * log(r.uniform())) * cos(2 * pi * r.uniform()) end
  for _ = 1, 10 do r.uniform() end
  return r
end

local function tor(d)                       -- shortest offset on the wrap-around world
  local L = G.L
  return (d + L / 2) % L - L / 2
end
G.tor = tor

function G.newWorld(seed)
  local rng = newRng(seed or 1)
  local W = { rng = rng, step = 0, food = {}, haz = {}, agents = {}, seed = seed or 1 }
  for i = 1, G.NFOOD do W.food[i] = { rng.uniform() * G.L, rng.uniform() * G.L } end
  for i = 1, G.NHAZ do W.haz[i] = { rng.uniform() * G.L, rng.uniform() * G.L } end
  for i, c in ipairs(G.CONTROLLERS) do
    local a = { ctrl = c, x = G.L / 2, y = G.L / 2, th = rng.uniform() * 2 * pi, hung = 0.5,
                eaten = 0, inhaz = 0, cL = 0, cR = 0, vL = G.V0, vR = G.V0 }
    if c == "gears" then a.net = G.newNet(false) elseif c == "hunger" then a.net = G.newNet(true) end
    W.agents[i] = a
  end
  return W
end

-- left and right sensor readings (0 to 1) for food and hazard
local function sense(W, a)
  local out = {}
  for si, side in ipairs({ 1, -1 }) do
    local sx = a.x + 3 * cos(a.th + 0.6 * side)
    local sy = a.y + 3 * sin(a.th + 0.6 * side)
    local fsum, hsum = 0, 0
    for i = 1, #W.food do
      local dx, dy = tor(W.food[i][1] - sx), tor(W.food[i][2] - sy)
      fsum = fsum + exp(-sqrt(dx * dx + dy * dy) / 12)
    end
    for i = 1, #W.haz do
      local dx, dy = tor(W.haz[i][1] - sx), tor(W.haz[i][2] - sy)
      local d = sqrt(dx * dx + dy * dy) - G.RHAZ
      if d < 0 then d = 0 end
      hsum = hsum + exp(-d / 6)
    end
    out[si] = { fsum < 1 and fsum or 1, hsum < 1 and hsum or 1 }
  end
  return out[1][1], out[1][2], out[2][1], out[2][2]      -- foodL, hazL, foodR, hazR
end

local function control(a, fL, hL, fR, hR)
  if a.ctrl == "none" then
    a.cL, a.cR = 0, 0
  elseif a.ctrl == "plain" then
    -- the same weighted sum the bridge chain settles to, computed directly
    a.cL = 0.375 * fR + 0.625 * hL
    a.cR = 0.375 * fL + 0.625 * hR
  else
    local n = a.net
    n.held[1][2] = G.F0 + G.AMP * fL; n.held[2][2] = G.F0 + G.AMP * fR
    n.held[3][2] = G.F0 + G.AMP * hL; n.held[4][2] = G.F0 + G.AMP * hR
    if n.held[5] then                                    -- full: on the band; hungry: 5 sigma away
      local v = G.F0 + 5 * a.hung * G.SIG
      n.held[5][2] = v; n.held[6][2] = v
    end
    G.stepNet(n, G.TG)
    a.cL = (n.cp[IDX.ML] - G.F0) / G.AMP                 -- read the motor chunks' carriers
    a.cR = (n.cp[IDX.MR] - G.F0) / G.AMP
  end
end

function G.stepWorld(W)
  local rng, na = W.rng, #W.agents
  W.step = W.step + 1
  for q = 0, na - 1 do
    local a = W.agents[(W.step + q) % na + 1]            -- rotate who moves first
    local fL, hL, fR, hR = sense(W, a)
    control(a, fL, hL, fR, hR)
    a.vL = G.V0 + G.GAIN * a.cL; a.vR = G.V0 + G.GAIN * a.cR
    a.th = a.th + (a.vR - a.vL) / G.WID + 0.05 * rng.normal()
    local v = 0.5 * (a.vL + a.vR)
    a.x = (a.x + v * cos(a.th)) % G.L; a.y = (a.y + v * sin(a.th)) % G.L
    for i = 1, #W.food do
      local dx, dy = tor(W.food[i][1] - a.x), tor(W.food[i][2] - a.y)
      if dx * dx + dy * dy < 9 then
        a.eaten = a.eaten + 1; a.hung = 0
        W.food[i] = { rng.uniform() * G.L, rng.uniform() * G.L }
      end
    end
    a.hung = a.hung + G.HUNGER_RATE
    if a.hung > 1 then a.hung = 1 end
    for i = 1, #W.haz do
      local dx, dy = tor(W.haz[i][1] - a.x), tor(W.haz[i][2] - a.y)
      if dx * dx + dy * dy < G.RHAZ * G.RHAZ then a.inhaz = a.inhaz + 1; break end
    end
  end
end

function G.ranking(W)
  local r = {}
  for i, a in ipairs(W.agents) do r[i] = a end
  table.sort(r, function(p, q)
    if p.eaten ~= q.eaten then return p.eaten > q.eaten end
    return p.inhaz < q.inhaz
  end)
  return r
end

function G.scoreboard(W)
  local lines = {}
  for i, a in ipairs(G.ranking(W)) do
    lines[i] = string.format("%d. %-20s food %3d   time in hazard %5.1f%%", i, G.LABEL[a.ctrl], a.eaten,
      100 * a.inhaz / (W.step > 0 and W.step or 1))
  end
  return lines
end

-- headless race when run directly:  lua gears.lua [seed] [steps]
local runDirect = (not love) and arg and arg[0] and arg[0]:match("gears%.lua$")
if runDirect then
  local seed, steps = tonumber(arg[1]) or 1, tonumber(arg[2]) or G.STEPS
  local W = G.newWorld(seed)
  print(string.format("Legal gears race: seed %d, %d steps, 4 creatures sharing %d food items", seed, steps, G.NFOOD))
  for s = 1, steps do
    G.stepWorld(W)
    if s % 500 == 0 or s == steps then
      print(string.format("-- step %d", s))
      for _, line in ipairs(G.scoreboard(W)) do print("   " .. line) end
    end
  end
  print("Winner: " .. G.LABEL[G.ranking(W)[1].ctrl])
end

return G
