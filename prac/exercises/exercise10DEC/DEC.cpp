#include "DEC.h"

atcg::Mesh::Point from_barycentric_coordinates(const atcg::Mesh::Point& v1,
                                               const atcg::Mesh::Point& v2,
                                               const atcg::Mesh::Point& v3,
                                               const atcg::Mesh::Point& bary)
{
    assert(abs(1.0 - bary.l1_norm()) < 1e-6);
    return v1 * bary[0] + v2 * bary[1] + v3 * bary[2];
}

// Get the barycentric coordinates of the circumcenter of a triangle defined by v1, v2, v3
atcg::Mesh::Point
bary_circumcenter(const atcg::Mesh::Point& v1, const atcg::Mesh::Point& v2, const atcg::Mesh::Point& v3)
{
    atcg::Mesh::Point bary;
    double a   = (v2 - v3).norm();
    double b   = (v3 - v1).norm();
    double c   = (v1 - v2).norm();
    bary[0]    = a * a * (b * b + c * c - a * a);
    bary[1]    = b * b * (c * c + a * a - b * b);
    bary[2]    = c * c * (a * a + b * b - c * c);
    double sum = bary[0] + bary[1] + bary[2];
    bary /= sum;
    return bary;
}

// Get the circumcenter of a triangle defined by v1, v2, v3
atcg::Mesh::Point circumcenter(const atcg::Mesh::Point& v1, const atcg::Mesh::Point& v2, const atcg::Mesh::Point& v3)
{
    return from_barycentric_coordinates(v1, v2, v3, bary_circumcenter(v1, v2, v3));
}

void compute_circumcenters(const std::shared_ptr<atcg::Mesh>& mesh)
{
    /// Exercise: - compute the circumcenter of each face and store it as a property on the mesh
    OpenMesh::FPropHandleT<atcg::Mesh::Point> circumcenter_property;
    mesh->get_property_handle(circumcenter_property, "circumcenter");

    // 
}

Eigen::SparseMatrix<double> build_d0(const std::shared_ptr<atcg::Mesh>& mesh)
{
    /// Exercise: - compute the primal derivative operator d0, which maps 0-forms to 1-forms
    ///           - The operator d0 is defined by the edges of the mesh, where each edge connects two vertices. The
    ///             operator d0 is a sparse matrix of size (number of edges) x (number of vertices), where each row
    ///             corresponds to an edge and each column corresponds to a vertex. The entries of the matrix are -1 for
    ///             the starting vertex of the edge and 1 for the ending vertex of the edge.
    ///           - Start and end vertex are defined with respect to halfedge(0) of each edge
    Eigen::SparseMatrix<double> d0(mesh->n_edges(), mesh->n_vertices());

    // 

    return d0;
}

Eigen::SparseMatrix<double> build_d1(const std::shared_ptr<atcg::Mesh>& mesh)
{
    /// ! This is only needed for the bonus exercise
    /// Exercise: - compute the primal derivative operator d1, which maps 1-forms to 2-forms
    ///           - The operator d1 is defined by the faces of the mesh, where each face is defined by three edges. The
    ///             operator d1 is a sparse matrix of size (number of faces) x (number of edges), where each row
    ///             corresponds to a face and each column corresponds to an edge. The entries of the matrix are -1 for
    ///             the edges that are oriented opposite to the face orientation and 1 for the edges that are oriented
    ///             in the same direction as the face orientation.
    ///           - The orientation has to be consistent with the orientation of d0, i.e., check if the halfedge of a
    ///             face is the same as mesh->halfedge_handle(mesh->edge_handle(heh), 0)
    Eigen::SparseMatrix<double> d1(mesh->n_faces(), mesh->n_edges());

    // 

    return d1;
}

Eigen::DiagonalMatrix<double, Eigen::Dynamic> build_star0(const std::shared_ptr<atcg::Mesh>& mesh)
{
    /// Exercise: - compute the hodge star for 0-forms, i.e. the ratio of dual vertex area to primal vertex area
    ///           - The dual vertex area is defined by its circumcenters of the adjacent faces (Voronoi areas)
    OpenMesh::FPropHandleT<atcg::Mesh::Point> circumcenter_property;
    mesh->get_property_handle(circumcenter_property, "circumcenter");
    Eigen::VectorXd diagonal = Eigen::VectorXd(mesh->n_vertices());

    // 

    return diagonal.asDiagonal();
}

Eigen::DiagonalMatrix<double, Eigen::Dynamic> build_star1(const std::shared_ptr<atcg::Mesh>& mesh)
{
    OpenMesh::FPropHandleT<atcg::Mesh::Point> circumcenter_property;
    mesh->get_property_handle(circumcenter_property, "circumcenter");

    Eigen::VectorXd diagonal(mesh->n_edges());

    /// Exercise:- compute the hodge star for 1-forms, i.e. the ratio of dual edge length to primal edge length
    ///          - The dual edge is defined by the two circumcenters of the adjacent faces of the primal edge. If the
    ///             primal edge is a boundary edge, use the midpoint of the boundary edge as one of the circumcenters.

    // 

    return diagonal.asDiagonal();
}

Eigen::DiagonalMatrix<double, Eigen::Dynamic> build_star2(const std::shared_ptr<atcg::Mesh>& mesh)
{
    OpenMesh::FPropHandleT<atcg::Mesh::Point> circumcenter_property;
    mesh->get_property_handle(circumcenter_property, "circumcenter");

    Eigen::VectorXd diagonal(mesh->n_faces());

    /// ! This is only needed for the bonus exercise
    /// Exercise: - compute the hodge star for 2-forms, i.e. the ratio of dual face area to primal face area
    ///           - The primal volume are the areas of the faces
    ///           - The dual volume of a face is 1, since the dual of a face is a vertex

    // 

    return diagonal.asDiagonal();
}