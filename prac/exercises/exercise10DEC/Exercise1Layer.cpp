#include <iostream>

#include <ATCG.h>

#include "DEC.h"
#include "ExerciseLayers.h"
#include <imgui.h>
#include <algorithm>
#include <queue>

#include <numeric>

using VertexHandle = atcg::Mesh::VertexHandle;
using EdgeHandle   = atcg::Mesh::EdgeHandle;

template<typename T>
struct LaplaceUniform
{
    atcg::Laplacian<T> calculate(const std::shared_ptr<atcg::Mesh>& mesh)
    {
        std::vector<Eigen::Triplet<T>> edge_weights;
        std::vector<Eigen::Triplet<T>> vertex_weights;
        size_t N = mesh->n_vertices();

        atcg::Laplacian<T> laplace;
        laplace.S.resize(N, N);
        laplace.M.resize(N, N);

        for(auto e_it = mesh->edges_begin(); e_it != mesh->edges_end(); ++e_it)
        {
            uint32_t i = e_it->v0().idx();
            uint32_t j = e_it->v1().idx();

            edge_weights.emplace_back(i, j, T(1.0));
            edge_weights.emplace_back(j, i, T(1.0));
            edge_weights.emplace_back(i, i, T(-1.0));
            edge_weights.emplace_back(j, j, T(-1.0));
        }

        for(auto v_it = mesh->vertices_begin(); v_it != mesh->vertices_end(); ++v_it)
        {
            vertex_weights.emplace_back(v_it->idx(), v_it->idx(), T(v_it->valence()));
        }

        laplace.S.setFromTriplets(edge_weights.begin(), edge_weights.end());
        laplace.M.setFromTriplets(vertex_weights.begin(), vertex_weights.end());

        return laplace;
    }
};

inline Eigen::SparseMatrix<double> build_laplace(const std::shared_ptr<atcg::Mesh>& mesh)
{
    Eigen::SparseMatrix<double> d0(mesh->n_edges(), mesh->n_vertices());
    Eigen::SparseMatrix<double> d1_dual(mesh->n_vertices(), mesh->n_edges());
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> star0(mesh->n_vertices());
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> star1(mesh->n_edges());
    Eigen::SparseMatrix<double> laplace;

    // Exercise: calculate the DEC laplacian, by explicitely calculating the neccessary primal and dual
    // derivative operators and the hodge stars.
    // Hints:
    // - For calculating the dual areas, sum the contributions of the triangles in the one-ring around the primal vertex
    // - Take care with the sign of the laplacian coming from the signs of the DEC operators,
    // - Take care when handling the mesh boundaries. The diffusion process should have divergence 0 (no sources and
    // sinks),
    //   so each row needs to sum to 0, even on the mesh boundaries where edges have only one neighbor triangle.
    // - Prefer to store Eigen Matrices / Vectors expclicitely with the right result type (e.g. Eigen::VectorXd) to make
    //   sure Eigen dervices the right types. The auto keyword and conversions on the same linke like M1.transpose() *
    //   M2 tend to fail to determine the right types in Eigen.
    // - You can use the circumcenter function to compute the circumcenter of a triangle
    // - You can use bary_circumcenter to get the barycentric coordinates of the circumcenter. This can be useful to
    // compute the dual area of a vertex
    // - The hodge star is given by dual_volume/primal_volume. The volume of a vertex is 1
    // - The dual edge defined by two adjacent circumcenters is orthogonal to the primal edge
    // - The dual edge defined by two adjacent circumcenters intersects the primal edge in its midpoint
    // - You can assume that the circumcenter is inside the primal face

    // 

    // Sanity checks

    assert(star1.rows() == star1.cols() && star1.rows() == mesh->n_edges());
    assert(star0.rows() == star0.cols() && star0.rows() == mesh->n_vertices());
    assert(d0.rows() == mesh->n_edges() && d0.cols() == mesh->n_vertices());

    double total_area = 0.0;
    for(auto fh: mesh->faces())
    {
        total_area += mesh->calc_face_area(fh);
    }

    if(abs(star0.diagonal().sum() - total_area) > 1e-4)
    {
        std::cerr << "Error: Wrong area in hodge star *_0: " << star0.diagonal().sum() << std::endl;
        std::cerr << "Mesh area: " << total_area << std::endl;
        // assert(false);
    }

    // assert(laplace.isApprox(laplace.transpose()));
    assert(laplace.rows() == mesh->n_vertices() && laplace.cols() == mesh->n_vertices());
    for(int i = 0; i < laplace.rows(); i++)
    {
        assert(abs(laplace.row(i).sum()) < 1e-4);
        // assert(abs(laplace.col(i).sum()) < 1e-6);
        assert(laplace.coeff(i, i) <= 0);
    }

    return laplace;
}


void Exercise1Layer::color_mesh(const std::shared_ptr<atcg::Mesh>& p_mesh, const Eigen::VectorXd& u)
{
    float max_abs_value = std::max(u.maxCoeff(), -u.minCoeff());
    for(auto vh: p_mesh->vertices())
    {
        if(u[vh.idx()] > 0)
            p_mesh->set_color(vh, {u[vh.idx()] / max_abs_value * 255, 0, 0});
        else
            p_mesh->set_color(vh, {0, 0, -u[vh.idx()] / max_abs_value * 255});
    }
}

// This is run at the start of the program
void Exercise1Layer::onAttach()
{
    const auto& window = atcg::Application::get()->getWindow();
    float aspect_ratio = (float)window->getWidth() / (float)window->getHeight();
    camera_controller  = std::make_shared<atcg::CameraController>(aspect_ratio);

    mesh_dec = atcg::IO::read_mesh("res/irregular_square.obj");
    // Add property per face to hold the circumcenter of each face
    mesh_dec->add_property(circumcenter_property, "circumcenter");
    compute_circumcenters(mesh_dec);
    mesh_dec->request_vertex_colors();

    mesh_uniform = atcg::IO::read_mesh("res/irregular_square.obj");
    mesh_uniform->request_vertex_colors();

    mesh_uniform->setPosition(glm::vec3(-0.5f, 0.5f, 0.0f));
    mesh_uniform->setRotation(glm::vec3(1, 0, 0), -glm::radians(90.0f));
    mesh_dec->setPosition(glm::vec3(-0.5f, 0.5f, 0.0f));
    mesh_dec->setRotation(glm::vec3(1, 0, 0), -glm::radians(90.0f));

    rendered_mesh = mesh_dec;

    Eigen::SparseMatrix<double> L_dec = build_laplace(mesh_dec);

    auto laplacian_uniform                = LaplaceUniform<double>().calculate(mesh_uniform);
    Eigen::SparseMatrix<double> L_uniform = laplacian_uniform.M.cwiseInverse() * laplacian_uniform.S;

    Eigen::VectorXd u0(mesh_dec->n_vertices());
    u0.setZero();
    int start_idx = 0;
    int end_idx   = 3;
    u0[start_idx] = 1.0;
    u0[end_idx]   = -1.0;

    double cfl_timestep = std::numeric_limits<double>::infinity();
    for(auto e_it = mesh_dec->edges_begin(); e_it != mesh_dec->edges_end(); ++e_it)
    {
        double length = mesh_dec->calc_edge_length(*e_it);
        if(length < cfl_timestep)
        {
            cfl_timestep = length;
        }
    }

    double delta_large = 50.0 * cfl_timestep;

    Eigen::VectorXd u_dec     = u0;
    Eigen::VectorXd u_uniform = u0;

    Eigen::SparseMatrix<double> identity(L_dec.cols(), L_dec.rows());
    identity.setIdentity();

    {
        atcg::Timer timer;

        Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
        solver.compute(identity - delta_large * L_dec);

        for(int32_t i = 0; i <= 1; ++i)
        {
            u_dec = solver.solve(u_dec);
        }

        std::cout << "Time: " << timer.elapsedSeconds() << "s\n";
    }

    {
        atcg::Timer timer;

        Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
        solver.compute(identity - delta_large * L_uniform);

        // Note that this Laplace needs more steps because of our normalization of M (and because it does not model
        // the area of the mesh properly)
        for(int32_t i = 0; i <= 1000; ++i)
        {
            u_uniform = solver.solve(u_uniform);
        }

        std::cout << "Time: " << timer.elapsedSeconds() << "s\n";
    }

    color_mesh(mesh_dec, u_dec);
    color_mesh(mesh_uniform, u_uniform);

    mesh_dec->uploadData();
    mesh_uniform->uploadData();
}

// This gets called each frame
void Exercise1Layer::onUpdate(float delta_time)
{
    camera_controller->onUpdate(delta_time);

    atcg::Renderer::clear();

    if(rendered_mesh && render_faces)
        atcg::Renderer::draw(rendered_mesh, atcg::ShaderManager::getShader("base"), camera_controller->getCamera());

    if(rendered_mesh && render_points)
        atcg::Renderer::drawPoints(rendered_mesh,
                                   glm::vec3(0),
                                   atcg::ShaderManager::getShader("base"),
                                   camera_controller->getCamera());

    if(rendered_mesh && render_edges)
        atcg::Renderer::drawLines(rendered_mesh, glm::vec3(1), camera_controller->getCamera());
}

void Exercise1Layer::onImGuiRender()
{
    ImGui::BeginMainMenuBar();

    if(ImGui::BeginMenu("Rendering"))
    {
        ImGui::MenuItem("Show Render Settings", nullptr, &show_render_settings);

        ImGui::EndMenu();
    }

    if(ImGui::BeginMenu("Exercise"))
    {
        ImGui::MenuItem("Show Settings", nullptr, &show_settings);
        ImGui::EndMenu();
    }

    ImGui::EndMainMenuBar();

    if(show_render_settings)
    {
        ImGui::Begin("Settings", &show_render_settings);

        ImGui::Checkbox("Render Vertices", &render_points);
        ImGui::Checkbox("Render Edges", &render_edges);
        ImGui::Checkbox("Render Mesh", &render_faces);
        ImGui::End();
    }

    if(show_settings)
    {
        ImGui::Begin("Exercise 1 Settings", &show_settings);

        if(rendered_mesh == mesh_dec)
        {
            if(ImGui::Button("Render Uniform Laplace"))
            {
                rendered_mesh = mesh_uniform;
            }
        }
        else
        {
            if(ImGui::Button("Render DEC Laplace"))
            {
                rendered_mesh = mesh_dec;
            }
        }

        ImGui::End();
    }
}

// This function is evaluated if an event (key, mouse, resize events, etc.) are triggered
void Exercise1Layer::onEvent(atcg::Event& event)
{
    camera_controller->onEvent(event);

    atcg::EventDispatcher dispatcher(event);
}
