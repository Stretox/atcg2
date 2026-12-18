#include <iostream>

#include <Core/EntryPoint.h>
#include <ATCG.h>

#include "DEC.h"
#include <algorithm>
#include <queue>
#include "ExerciseLayers.h"
#include <imgui.h>

class Exercise10Layer : public atcg::Layer
{
public:
    Exercise10Layer(const std::string& name) : atcg::Layer(name) {}


    // This is run at the start of the program
    virtual void onAttach() override
    {
        exercise1_layer = std::make_shared<Exercise1Layer>();
        exercise2_layer = std::make_shared<Exercise2Layer>();

        exercise1_layer->onAttach();
        exercise2_layer->onAttach();

        active_layer = exercise1_layer;
    }

    // This gets called each frame
    virtual void onUpdate(float delta_time) override { active_layer.lock()->onUpdate(delta_time); }

    virtual void onImGuiRender() override
    {
        ImGui::Begin("Exercise Selection");
        if(ImGui::Button("Exercise 1"))
        {
            active_layer = exercise1_layer;
        }
        if(ImGui::Button("Exercise 2"))
        {
            active_layer = exercise2_layer;
        }
        ImGui::End();

        active_layer.lock()->onImGuiRender();
    }

    // This function is evaluated if an event (key, mouse, resize events, etc.) are triggered
    virtual void onEvent(atcg::Event& event) override { active_layer.lock()->onEvent(event); }

private:
    std::shared_ptr<Layer> exercise1_layer;
    std::shared_ptr<Layer> exercise2_layer;
    std::weak_ptr<Layer> active_layer;
};

class Exercise10 : public atcg::Application
{
public:
    Exercise10() : atcg::Application() { pushLayer(new Exercise10Layer("Layer")); }

    ~Exercise10() {}
};

atcg::Application* atcg::createApplication()
{
    return new Exercise10;
}