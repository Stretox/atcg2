#pragma once

#include <Core/Layer.h>
#include <random>

class Exercise1Layer : public atcg::Layer
{
public:
    Exercise1Layer() : atcg::Layer("Exercise 1") {}

    void onAttach() override;

    void onDetach() override {}

    void onUpdate(float delta_time) override;

    void onImGuiRender() override;

    void onEvent(atcg::Event& event) override;

private:
    void color_mesh(const std::shared_ptr<atcg::Mesh>& p_mesh, const Eigen::VectorXd& u);

    std::shared_ptr<atcg::CameraController> camera_controller;
    std::shared_ptr<atcg::Mesh> mesh_dec;
    std::shared_ptr<atcg::Mesh> mesh_uniform;
    std::shared_ptr<atcg::Mesh> rendered_mesh;

    Eigen::SparseMatrix<double> laplacian;

    bool show_render_settings = false;
    bool render_faces         = true;
    bool render_points        = false;
    bool render_edges         = false;

    OpenMesh::FPropHandleT<atcg::Mesh::Point> circumcenter_property;

    bool show_settings = true;
};

class Exercise2Layer : public atcg::Layer
{
public:
    Exercise2Layer() : atcg::Layer("Exercise 2") {}

    void onAttach() override;

    void onDetach() override {}

    void onUpdate(float delta_time) override;

    void onImGuiRender() override;

    void onEvent(atcg::Event& event) override;

private:
    void compute_tangent_frames(const std::shared_ptr<atcg::Mesh>& mesh);

    void initialize_form(const std::shared_ptr<atcg::Mesh>& mesh);

    void upload_vector_field();

    void reconstruct_vector_field(const std::shared_ptr<atcg::Mesh>& mesh);

    void smooth_form(const std::shared_ptr<atcg::Mesh>& mesh);

    Eigen::VectorXd get_form(const std::shared_ptr<atcg::Mesh>& mesh);

    void set_form(const std::shared_ptr<atcg::Mesh>& mesh, const Eigen::VectorXd& form);

    std::shared_ptr<atcg::CameraController> camera_controller;
    std::shared_ptr<atcg::Mesh> bunny_mesh;
    std::shared_ptr<atcg::Shader> vector_shader;

    std::shared_ptr<atcg::VertexBuffer> vector_vbo;
    std::shared_ptr<atcg::IndexBuffer> vector_ibo;
    std::shared_ptr<atcg::VertexArray> vector_vao;

    Eigen::SparseMatrix<double> laplacian;

    bool show_render_settings = false;
    bool render_faces         = true;
    bool render_points        = false;
    bool render_edges         = false;

    using TangentProperty     = OpenMesh::EPropHandleT<std::pair<atcg::Mesh::Normal, atcg::Mesh::Normal>>;
    using VectorFieldProperty = OpenMesh::EPropHandleT<atcg::Mesh::Normal>;
    using FormProperty        = OpenMesh::EPropHandleT<double>;
    TangentProperty tangent_frame_property;
    VectorFieldProperty vector_field_property;
    FormProperty form_property;

    OpenMesh::FPropHandleT<atcg::Mesh::Point> circumcenter_property;

    std::random_device rd;
    std::mt19937 gen = std::mt19937(rd());

    Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;

    // Normal distribution: mean = 0, standard deviation = 1
    std::normal_distribution<double> dist = std::normal_distribution<double>(0.0, 1.0);

    bool show_settings = true;
};