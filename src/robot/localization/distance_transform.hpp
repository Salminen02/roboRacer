#pragma once
// Tarkka euklidinen etäisyysmuunnos (EDT) ruudukolle (Felzenszwalb & Huttenlocher 2012):
// ensin 1D-muunnos sarakkeittain, sitten riveittäin, O(solut).
// Käyttäjät: OccupancyMap (partikkelisuodin), SLAMin sovituskartta (LikelihoodField).

#include <cmath>
#include <limits>
#include <vector>

namespace dt {

// 1D: d[q] = min_p ((q − p)² + f[p]), alaverhon (parabolien) avulla O(n).
inline void transform1d(const std::vector<double>& f, std::vector<double>& d)
{
    const int n = static_cast<int>(f.size());
    std::vector<int> v(n);
    std::vector<double> z(n + 1);
    int k = 0;
    v[0] = 0;
    z[0] = -std::numeric_limits<double>::infinity();
    z[1] = std::numeric_limits<double>::infinity();
    for (int q = 1; q < n; ++q) {
        double s;
        while (true) {
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k]);
            if (s > z[k] || k == 0) break;
            --k;
        }
        if (s <= z[k]) {  // k == 0 ja uusi parabola peittää vanhan kokonaan
            v[0] = q;
            z[1] = std::numeric_limits<double>::infinity();
            continue;
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = std::numeric_limits<double>::infinity();
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) ++k;
        d[q] = (q - v[k]) * (q - v[k]) + f[v[k]];
    }
}

// occupied[y·w + x] -> etäisyys lähimpään varattuun soluun SOLUINA (keskipisteestä keskipisteeseen).
// Jos varattuja soluja ei ole, tulos on hyvin suuri (~1e10).
inline std::vector<double> euclidean(const std::vector<bool>& occupied, int w, int h)
{
    constexpr double inf = 1e20;
    std::vector<double> f(static_cast<size_t>(w) * h);
    for (size_t i = 0; i < f.size(); ++i) f[i] = occupied[i] ? 0.0 : inf;
    std::vector<double> line, out;
    auto pass = [&](int n, auto get, auto set) {
        line.resize(n);
        out.resize(n);
        for (int i = 0; i < n; ++i) line[i] = get(i);
        transform1d(line, out);
        for (int i = 0; i < n; ++i) set(i, out[i]);
    };
    for (int x = 0; x < w; ++x)
        pass(h, [&](int y) { return f[static_cast<size_t>(y) * w + x]; },
             [&](int y, double v) { f[static_cast<size_t>(y) * w + x] = v; });
    for (int y = 0; y < h; ++y)
        pass(w, [&](int x) { return f[static_cast<size_t>(y) * w + x]; },
             [&](int x, double v) { f[static_cast<size_t>(y) * w + x] = v; });
    for (auto& v : f) v = std::sqrt(v);
    return f;
}

}  // namespace dt
