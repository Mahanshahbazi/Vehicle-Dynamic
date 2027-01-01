function x = bisection(F, range, tol)
% Bracketed scalar root search with a finite iteration limit.
a = range(1); b = range(2);
fa = F(a); fb = F(b);
if ~all(isfinite([fa, fb])) || a >= b || tol <= 0
    error('Invalid bisection interval or tolerance.');
end
if abs(fa) <= tol, x = a; return; end
if abs(fb) <= tol, x = b; return; end
if sign(fa) == sign(fb)
    error('The interval does not bracket a root.');
end
for k = 1:100
    x = a + (b-a)/2;
    fx = F(x);
    if ~isfinite(fx), error('Non-finite function value.'); end
    if abs(fx) <= tol || (b-a)/2 <= tol, return; end
    if sign(fa) == sign(fx)
        a = x; fa = fx;
    else
        b = x;
    end
end
error('Bisection did not converge.');
end
