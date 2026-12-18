#pragma once

#include <Eigen/Sparse>
#include <DataStructure/Mesh.h>

atcg::Mesh::Point from_barycentric_coordinates(const atcg::Mesh::Point& v1,
                                               const atcg::Mesh::Point& v2,
                                               const atcg::Mesh::Point& v3,
                                               const atcg::Mesh::Point& bary);

// Get the barycentric coordinates of the circumcenter of a triangle defined by v1, v2, v3
atcg::Mesh::Point
bary_circumcenter(const atcg::Mesh::Point& v1, const atcg::Mesh::Point& v2, const atcg::Mesh::Point& v3);

// Get the circumcenter of a triangle defined by v1, v2, v3
atcg::Mesh::Point circumcenter(const atcg::Mesh::Point& v1, const atcg::Mesh::Point& v2, const atcg::Mesh::Point& v3);

void compute_circumcenters(const std::shared_ptr<atcg::Mesh>& mesh);

Eigen::SparseMatrix<double> build_d0(const std::shared_ptr<atcg::Mesh>& mesh);

Eigen::SparseMatrix<double> build_d1(const std::shared_ptr<atcg::Mesh>& mesh);

Eigen::DiagonalMatrix<double, Eigen::Dynamic> build_star0(const std::shared_ptr<atcg::Mesh>& mesh);

Eigen::DiagonalMatrix<double, Eigen::Dynamic> build_star1(const std::shared_ptr<atcg::Mesh>& mesh);

Eigen::DiagonalMatrix<double, Eigen::Dynamic> build_star2(const std::shared_ptr<atcg::Mesh>& mesh);