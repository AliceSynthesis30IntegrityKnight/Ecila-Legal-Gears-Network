for i = 1, N do local t = tau[i] or 0
  for j = 1, N do if j ~= i then local m = r[i]*w[i] - c[i][j]*r[j]*w[j]
    t = t - r[i] * A[i][j] * (1 + m*m/(p*s2))^(-p) * m end end
  dw[i] = t / I[i] end
for i = 1, N do w[i] = w[i] + dt * dw[i] end
