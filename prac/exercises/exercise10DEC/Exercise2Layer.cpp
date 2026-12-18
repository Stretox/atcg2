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


inline Eigen::SparseMatrix<double> build_edge_laplace(const std::shared_ptr<atcg::Mesh>& mesh)
{
    Eigen::SparseMatrix<double> d0(mesh->n_edges(), mesh->n_vertices());
    Eigen::SparseMatrix<double> d1(mesh->n_faces(), mesh->n_edges());

    Eigen::SparseMatrix<double> d0_dual(mesh->n_edges(), mesh->n_faces());
    Eigen::SparseMatrix<double> d1_dual(mesh->n_vertices(), mesh->n_edges());

    Eigen::DiagonalMatrix<double, Eigen::Dynamic> star0(mesh->n_vertices());
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> star1(mesh->n_edges());
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> star2(mesh->n_faces());
    Eigen::SparseMatrix<double> laplace;

    /// Exercise: Compute the edge Laplace operator using the DEC operators d0, d1, star0, star1, and star2


    // 

    // Sanity checks

    assert(star1.rows() == star1.cols() && star1.rows() == mesh->n_edges());
    assert(star0.rows() == star0.cols() && star0.rows() == mesh->n_vertices());
    assert(star2.rows() == star2.cols() && star2.rows() == mesh->n_faces());
    assert(d1.rows() == mesh->n_faces() && d1.cols() == mesh->n_edges());
    assert(d0.rows() == mesh->n_edges() && d0.cols() == mesh->n_vertices());
    assert((d1 * d0).norm() < 1e-6);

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

    if(abs(star2.inverse().diagonal().sum() - total_area) > 1e-4)
    {
        std::cerr << "Error: Wrong area in hodge star *_2: " << star2.inverse().diagonal().sum() << std::endl;
        std::cerr << "Mesh area: " << total_area << std::endl;
        // assert(false);
    }

    // assert(laplace.isApprox(laplace.transpose()));
    assert(laplace.rows() == mesh->n_edges() && laplace.cols() == mesh->n_edges());

    /// Comment this out for debugging to verify your implementation
    /// Because it converts the sparse matrix to a dense matrix, it can be very slow for large meshes.

    // Eigen::MatrixXd weightedL = star1 * laplace;

    // Eigen::MatrixXd weightedLT = laplace.transpose() * star1;

    // assert((weightedL - weightedLT).norm() < 1e-8);

    return laplace;
}

// Compute a tangent frame for each edge
void Exercise2Layer::compute_tangent_frames(const std::shared_ptr<atcg::Mesh>& mesh)
{
    for(auto e_it = mesh->edges_begin(); e_it != mesh->edges_end(); ++e_it)
    {
        auto heh0 = e_it->halfedge(0);
        auto heh1 = e_it->halfedge(1);
        auto t    = mesh->point(heh0.to()) - mesh->point(heh0.from());
        t         = t.normalize();

        atcg::Mesh::Normal n(0.0, 0.0, 0.0);
        if(!mesh->is_boundary(heh0))
        {
            n += mesh->normal(mesh->face_handle(heh0));
        }
        if(!mesh->is_boundary(heh1))
        {
            n += mesh->normal(mesh->face_handle(heh1));
        }
        n                                             = n.normalize();
        mesh->property(tangent_frame_property, *e_it) = std::make_pair(t, t.cross(n));
    }
}

// Randomly initializes the 1-form on the edges of the mesh
void Exercise2Layer::initialize_form(const std::shared_ptr<atcg::Mesh>& mesh)
{
    for(auto eh: mesh->edges())
    {
        mesh->property(form_property, eh) = dist(gen);
    }
}

// Uploads the vector field onto the GPU for rendering
void Exercise2Layer::upload_vector_field()
{
    std::vector<glm::vec3> vector_points(bunny_mesh->n_edges() * 2);
    std::vector<uint32_t> vector_indices(bunny_mesh->n_edges() * 2);

    for(auto eh: bunny_mesh->edges())
    {
        auto vector = bunny_mesh->property(vector_field_property, eh);
        // compute edge midpoint
        auto heh0  = bunny_mesh->halfedge_handle(eh, 0);
        auto point = (bunny_mesh->point(heh0.from()) + bunny_mesh->point(heh0.to())) * 0.5f;

        glm::vec3 p(point[0], point[1], point[2]);
        glm::vec3 n(vector[0], vector[1], vector[2]);

        vector_points[eh.idx() * 2 + 0] = p;
        vector_points[eh.idx() * 2 + 1] = p + n * 0.1f;

        vector_indices[eh.idx() * 2 + 0] = eh.idx() * 2 + 0;
        vector_indices[eh.idx() * 2 + 1] = eh.idx() * 2 + 1;
    }
    vector_vbo->setData(vector_points.data(), vector_points.size() * sizeof(glm::vec3));
    vector_ibo->setData(vector_indices.data(), vector_indices.size());
}

// Reconstructs the vector field from the 1-form on the edges of the mesh
// This is done by solving a least-squares problem for each face, and then averaging the results for each edge
void Exercise2Layer::reconstruct_vector_field(const std::shared_ptr<atcg::Mesh>& mesh)
{
    std::vector<Eigen::Vector3d> face_vectors(mesh->n_faces());
    for(auto fh: mesh->faces())
    {
        Eigen::Matrix<double, 3, 2> A = Eigen::Matrix<double, 3, 2>::Zero(3, 2);
        Eigen::Vector3d b             = Eigen::Vector3d::Zero(3);

        int row = 0;

        // Get the three face vertices.
        std::vector<Eigen::Vector3d> p;

        for(auto fv_it = mesh->fv_begin(fh); fv_it != mesh->fv_end(fh); ++fv_it)
        {
            auto p_mesh = mesh->point(*fv_it);
            p.emplace_back(p_mesh[0], p_mesh[1], p_mesh[2]);
        }

        // Construct a face tangent frame from two face edges.
        Eigen::Vector3d e1 = p[1] - p[0];
        Eigen::Vector3d e2 = p[2] - p[0];

        Eigen::Vector3d u = e1.normalized();

        Eigen::Vector3d n = e1.cross(e2).normalized();

        Eigen::Vector3d v = n.cross(u).normalized();

        // Assemble the least-squares system.
        for(auto fh_it = mesh->fh_begin(fh); fh_it != mesh->fh_end(fh); ++fh_it)
        {
            auto heh = *fh_it;
            auto eh  = mesh->edge_handle(heh);

            // Global edge orientation, matching d0 and form.
            auto global_heh = mesh->halfedge_handle(eh, 0);

            auto gv0 = mesh->from_vertex_handle(global_heh);
            auto gv1 = mesh->to_vertex_handle(global_heh);

            auto q_mesh = mesh->point(gv1) - mesh->point(gv0);

            Eigen::Vector3d q(q_mesh[0], q_mesh[1], q_mesh[2]);

            double len = q.norm();

            if(len < 1e-12) continue;

            Eigen::Vector3d te = q / len;

            A(row, 0) = u.dot(te);
            A(row, 1) = v.dot(te);

            b(row) = mesh->property(form_property, eh) / len;

            ++row;
        }

        Eigen::Vector2d x = A.colPivHouseholderQr().solve(b);

        // Reconstruct the 3D tangent vector on the face.
        Eigen::Vector3d Xf     = x(0) * u + x(1) * v;
        face_vectors[fh.idx()] = Xf;
    }

    for(auto eh: mesh->edges())
    {
        auto heh0 = mesh->halfedge_handle(eh, 0);
        auto heh1 = mesh->halfedge_handle(eh, 1);

        auto fh0 = mesh->face_handle(heh0);
        auto fh1 = mesh->face_handle(heh1);

        Eigen::Vector3d Xf0(0, 0, 0);
        Eigen::Vector3d Xf1(0, 0, 0);

        if(fh0.is_valid()) Xf0 = face_vectors[fh0.idx()];

        if(fh1.is_valid()) Xf1 = face_vectors[fh1.idx()];

        auto tangent_frame = mesh->property(tangent_frame_property, eh);
        auto t             = Eigen::Vector3d(tangent_frame.first[0], tangent_frame.first[1], tangent_frame.first[2]);
        auto b             = Eigen::Vector3d(tangent_frame.second[0], tangent_frame.second[1], tangent_frame.second[2]);

        auto u0 = Xf0.dot(t);
        auto v0 = Xf0.dot(b);

        auto u1 = Xf1.dot(t);
        auto v1 = Xf1.dot(b);

        auto Xf0_reconstructed = u0 * t + v0 * b;
        auto Xf1_reconstructed = u1 * t + v1 * b;

        Eigen::Vector3d Xe = (Xf0_reconstructed + Xf1_reconstructed) * 0.5;

        mesh->property(vector_field_property, eh) = atcg::Mesh::Normal(Xe[0], Xe[1], Xe[2]).normalized();
    }
}

void Exercise2Layer::smooth_form(const std::shared_ptr<atcg::Mesh>& mesh)
{
    Eigen::VectorXd form = get_form(mesh);

    form = solver.solve(form);

    set_form(mesh, form);
}

Eigen::VectorXd Exercise2Layer::get_form(const std::shared_ptr<atcg::Mesh>& mesh)
{
    Eigen::VectorXd form(mesh->n_edges());
    for(auto eh: mesh->edges())
    {
        form(eh.idx()) = mesh->property(form_property, eh);
    }
    return form;
}

void Exercise2Layer::set_form(const std::shared_ptr<atcg::Mesh>& mesh, const Eigen::VectorXd& form)
{
    for(auto eh: mesh->edges())
    {
        mesh->property(form_property, eh) = form(eh.idx());
    }
}

// This is run at the start of the program
void Exercise2Layer::onAttach()
{
    const auto& window = atcg::Application::get()->getWindow();
    float aspect_ratio = (float)window->getWidth() / (float)window->getHeight();
    camera_controller  = std::make_shared<atcg::CameraController>(aspect_ratio);

    vector_shader = std::make_shared<atcg::Shader>("exercises/Exercise10DEC/"
                                                   "vector.vs",
                                                   "exercises/Exercise10DEC/"
                                                   "vector.fs");

    bunny_mesh = atcg::IO::read_mesh("res/bunny_3k_acute.obj");
    bunny_mesh->request_face_normals();
    bunny_mesh->add_property(tangent_frame_property, "tangent_frame");
    bunny_mesh->add_property(vector_field_property, "vector_field");
    bunny_mesh->add_property(circumcenter_property, "circumcenter");
    bunny_mesh->add_property(form_property, "form");
    bunny_mesh->update_normals();
    atcg::normalize(bunny_mesh);
    compute_circumcenters(bunny_mesh);

    laplacian = build_edge_laplace(bunny_mesh);

    Eigen::SparseMatrix<double> identity(bunny_mesh->n_edges(), bunny_mesh->n_edges());
    identity.setIdentity();
    double step_size = 0.001;
    solver.compute(identity - step_size * laplacian);

    compute_tangent_frames(bunny_mesh);
    initialize_form(bunny_mesh);
    reconstruct_vector_field(bunny_mesh);

    bunny_mesh->uploadData();

    vector_vao = std::make_shared<atcg::VertexArray>();

    vector_vbo = std::make_shared<atcg::VertexBuffer>(bunny_mesh->n_edges() * 2 * sizeof(glm::vec3));
    vector_vbo->setLayout({{atcg::ShaderDataType::Float3, "a_Position"}});
    vector_ibo = std::make_shared<atcg::IndexBuffer>(bunny_mesh->n_edges() * 2);
    vector_vao->addVertexBuffer(vector_vbo);
    vector_vao->setIndexBuffer(vector_ibo);

    upload_vector_field();
}

// This gets called each frame
void Exercise2Layer::onUpdate(float delta_time)
{
    camera_controller->onUpdate(delta_time);

    atcg::Renderer::clear();

    if(bunny_mesh && render_faces)
        atcg::Renderer::draw(bunny_mesh, atcg::ShaderManager::getShader("base"), camera_controller->getCamera());

    if(bunny_mesh && render_points)
        atcg::Renderer::drawPoints(bunny_mesh,
                                   glm::vec3(0),
                                   atcg::ShaderManager::getShader("base"),
                                   camera_controller->getCamera());

    if(bunny_mesh && render_edges) atcg::Renderer::drawLines(bunny_mesh, glm::vec3(1), camera_controller->getCamera());

    if(bunny_mesh)
    {
        atcg::Renderer::drawLines(vector_vao, glm::vec3(1), vector_shader, camera_controller->getCamera(), false);
    }
}

void Exercise2Layer::onImGuiRender()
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

    ImGui::Begin("Exercise 2 Settings", &show_settings);

    if(ImGui::Button("Reset Vector Field"))
    {
        initialize_form(bunny_mesh);
        reconstruct_vector_field(bunny_mesh);
        upload_vector_field();
    }

    if(ImGui::Button("Smoothing Step"))
    {
        smooth_form(bunny_mesh);

        reconstruct_vector_field(bunny_mesh);
        upload_vector_field();
    }

    ImGui::End();
}

// This function is evaluated if an event (key, mouse, resize events, etc.) are triggered
void Exercise2Layer::onEvent(atcg::Event& event)
{
    camera_controller->onEvent(event);

    atcg::EventDispatcher dispatcher(event);
}
