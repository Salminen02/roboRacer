#pragma once
// 2D pose graph -optimointi (graph SLAM -takaosa).
//
// Solmut = avainkehysten asennot maailmassa [x, y, yaw]. Reuna (i, j, z, Ω): mitattu
// suhteellinen asento z = between(x_i, x_j) ja sen informaatiomatriisi Ω (3×3, [x, y, yaw]).
// Virhe (g2o:n SE2-muoto):
//   e_xy  = R_zᵀ (R_iᵀ (t_j − t_i) − t_z)
//   e_yaw = wrap(yaw_j − yaw_i − yaw_z)
// Minimoidaan Σ ρ(eᵀ Ω e) Gauss–Newtonilla, harva Cholesky (Eigen SimplicialLDLT).
// Solmu 0 kiinnitetään (kartan origo = ensimmäinen avainkehys), muuten ratkaisu kelluu.
// robust = true: Cauchy-painotus (silmukan sulkemiset: väärä sulkeminen ei vedä koko
// karttaa vinoon, vaan sen paino pienenee, kun ristiriita muuhun graafiin on suuri).

#include "../localization/pose2d.hpp"

#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <cmath>
#include <vector>

class PoseGraph {
public:
    struct Edge {
        int from, to;
        Pose2D measurement;
        Eigen::Matrix3d information;
        bool robust = false;
    };

    int addNode(const Pose2D& initial)
    {
        nodes_.push_back(initial);
        return static_cast<int>(nodes_.size()) - 1;
    }

    void addEdge(int from, int to, const Pose2D& measurement, const Eigen::Matrix3d& information, bool robust = false)
    {
        edges_.push_back({from, to, measurement, information, robust});
    }

    // Palauttaa lopullisen kokonaiskustannuksen Σ ρ(eᵀΩe).
    double optimize(int iterations = 10, double robustScale = 1.0)
    {
        const int n = static_cast<int>(nodes_.size());
        double cost = 0.0;
        for (int it = 0; it < iterations && n > 1; ++it) {
            std::vector<Eigen::Triplet<double>> triplets;
            triplets.reserve(edges_.size() * 36 + 3);
            Eigen::VectorXd b = Eigen::VectorXd::Zero(3 * n);
            cost = 0.0;
            for (const auto& edge : edges_) {
                Eigen::Matrix3d A, B;
                const Eigen::Vector3d e = error(edge, &A, &B);
                const double chi2 = e.dot(edge.information * e);
                // Cauchy: ρ(s) = c² log(1 + s/c²), paino ρ'(s) = 1 / (1 + s/c²).
                double w = 1.0;
                if (edge.robust) {
                    const double c2 = robustScale * robustScale;
                    w = 1.0 / (1.0 + chi2 / c2);
                    cost += c2 * std::log1p(chi2 / c2);
                } else {
                    cost += chi2;
                }
                const Eigen::Matrix3d O = w * edge.information;
                const Eigen::Matrix3d Hii = A.transpose() * O * A, Hij = A.transpose() * O * B,
                                      Hjj = B.transpose() * O * B;
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        triplets.emplace_back(3 * edge.from + r, 3 * edge.from + c, Hii(r, c));
                        triplets.emplace_back(3 * edge.from + r, 3 * edge.to + c, Hij(r, c));
                        triplets.emplace_back(3 * edge.to + r, 3 * edge.from + c, Hij(c, r));
                        triplets.emplace_back(3 * edge.to + r, 3 * edge.to + c, Hjj(r, c));
                    }
                b.segment<3>(3 * edge.from) += A.transpose() * O * e;
                b.segment<3>(3 * edge.to) += B.transpose() * O * e;
            }
            for (int k = 0; k < 3; ++k) triplets.emplace_back(k, k, 1e9);  // solmu 0 kiinni
            Eigen::SparseMatrix<double> H(3 * n, 3 * n);
            H.setFromTriplets(triplets.begin(), triplets.end());
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(H);
            if (solver.info() != Eigen::Success) break;
            const Eigen::VectorXd dx = -solver.solve(b);
            for (int i = 0; i < n; ++i) {
                nodes_[i].x += dx[3 * i];
                nodes_[i].y += dx[3 * i + 1];
                nodes_[i].yaw = wrapAngle(nodes_[i].yaw + dx[3 * i + 2]);
            }
            if (dx.cwiseAbs().maxCoeff() < 1e-6) break;
        }
        return cost;
    }

    int size() const { return static_cast<int>(nodes_.size()); }
    const Pose2D& node(int i) const { return nodes_[i]; }
    const std::vector<Edge>& edges() const { return edges_; }

    // Reunan virhe ja Jakobiaanit A = ∂e/∂x_i, B = ∂e/∂x_j.
    Eigen::Vector3d error(const Edge& edge, Eigen::Matrix3d* A = nullptr, Eigen::Matrix3d* B = nullptr) const
    {
        const Pose2D& xi = nodes_[edge.from];
        const Pose2D& xj = nodes_[edge.to];
        const Pose2D& z = edge.measurement;
        const double ci = std::cos(xi.yaw), si = std::sin(xi.yaw);
        const double cz = std::cos(z.yaw), sz = std::sin(z.yaw);
        const double dx = xj.x - xi.x, dy = xj.y - xi.y;
        const double lx = ci * dx + si * dy, ly = -si * dx + ci * dy;  // R_iᵀ (t_j − t_i)
        const double ex = lx - z.x, ey = ly - z.y;
        const Eigen::Vector3d e(cz * ex + sz * ey, -sz * ex + cz * ey, wrapAngle(xj.yaw - xi.yaw - z.yaw));
        if (A) {
            Eigen::Matrix2d Rz_T;
            Rz_T << cz, sz, -sz, cz;
            Eigen::Matrix2d Ri_T;
            Ri_T << ci, si, -si, ci;
            const Eigen::Vector2d dRi_T_dt(-si * dx + ci * dy, -ci * dx - si * dy);  // ∂(R_iᵀ)/∂yaw · (t_j − t_i)
            A->setZero();
            B->setZero();
            A->topLeftCorner<2, 2>() = -Rz_T * Ri_T;
            A->block<2, 1>(0, 2) = Rz_T * dRi_T_dt;
            (*A)(2, 2) = -1.0;
            B->topLeftCorner<2, 2>() = Rz_T * Ri_T;
            (*B)(2, 2) = 1.0;
        }
        return e;
    }

private:
    std::vector<Pose2D> nodes_;
    std::vector<Edge> edges_;
};
