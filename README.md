# Ecila-Legal-Gears-Network
this is the math repostitory for the project
Consistency condition for a pair, and around any closed loop:

zᵢ·ζ̄ⱼ = 1, ∏ₙ (wₙRₙ)·e^(i·Σₙ(θₙ − φₙ)) = 1

Mismatch and legality for gears i and j, with radius r and angular speed ω:

mᵢⱼ = rᵢωᵢ + rⱼωⱼ

Lᵢⱼ = exp(−mᵢⱼ² / σ²)

Runner equation:

Iᵢ·dωᵢ/dt = −rᵢ · Σ_{j≠i} Aᵢⱼ · Lᵢⱼ · mᵢⱼ + τᵢ

Here Iᵢ is the inertia, Aᵢⱼ = Aⱼᵢ is the coupling strength (constant for all-to-all), σ sets how wide legality is, and τᵢ is any external drive (zero for an undriven gear).

Equivalent one-line form:

Iᵢ·dωᵢ/dt = −∂E/∂ωᵢ + τᵢ, with E = −(σ²/2) · Σ_{i<j} Aᵢⱼ · exp(−mᵢⱼ² / σ²)

Properties:

With no drive, dE/dt = −Σ Iᵢ·(dωᵢ/dt)² ≤ 0, so the system always runs downhill and settles.
Each link applies the same tooth force to both gears, so every link is two-way and no link creates energy.
Once the gears have split into two counter-rotating sets (sᵢ = ±1) and same-set legality is negligible, Σ sᵢ·Iᵢωᵢ/rᵢ is constant when there is no drive.

Signed mismatch. Give each link a sign cᵢⱼ = cⱼᵢ = ±1:

mᵢⱼ = rᵢωᵢ − cᵢⱼ·rⱼωⱼ

cᵢⱼ = −1 is the mesh used so far: the pair is legal when counter-rotating.
cᵢⱼ = +1 is legal when the pair turns the same way (like a belt, an internal gear, or an idler in between).

Legality and the runner equation keep their form, with one sign carried through:

Lᵢⱼ = (1 + mᵢⱼ² / (p·σ²))^(−p)

Iᵢ·dωᵢ/dt = −rᵢ · Σ_{j≠i} Aᵢⱼ · Lᵢⱼ · mᵢⱼ + τᵢ

cᵢⱼ = e^(iαᵢⱼ), gives mᵢⱼ = zᵢ − cᵢⱼ·zⱼ in the complex form. The ±1 case is then the special case of phases 0 and π, and the loop condition is that the phases around any loop add to a multiple of 2π.

Check. Take the complex form with phase couplings cᵢⱼ (|cᵢⱼ| = 1, cⱼᵢ = c̄ᵢⱼ):

mᵢⱼ = rᵢzᵢ − cᵢⱼ·rⱼzⱼ, Iᵢ·dzᵢ/dt = −rᵢ · Σ_{j≠i} Aᵢⱼ·Lᵢⱼ·mᵢⱼ + τᵢ

Differentiating Q = Σᵢ ūᵢ·Iᵢ·zᵢ and pairing up the two ends of each link (using mⱼᵢ = −c̄ᵢⱼ·mᵢⱼ):

dQ/dt = −Σ_{i<j} Aᵢⱼ·Lᵢⱼ·mᵢⱼ · (rᵢūᵢ − c̄ᵢⱼ·rⱼūⱼ) + Σᵢ ūᵢ·τᵢ

The bracket vanishes for every link exactly when

rᵢuᵢ = cᵢⱼ·rⱼuⱼ for every coupled pair,

which says u has zero mismatch everywhere. So:

Q is conserved (with no drive) if and only if u is a fully legal state.

rᵢ·uᵢ = cᵢⱼ·rⱼ·uⱼ ⟺ z·ζ̄ = 1

you just add a gear at the ratio as the Hz of the signal, the object itself carries the signal per Hz just match the Hz and you forever get the signal for the data, don't train a readout simply plug it in.

Ecila Wave:
∂ₜ²Ψᵢ = −aᵢ∗ (∑ⱼ aⱼΨⱼ) exp(−|∑ⱼ aⱼΨⱼ|²)
