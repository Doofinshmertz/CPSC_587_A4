/**
 * CPSC 587 W26 Assignment 4
 * @name Holden Holzer
 * @email holden.holzer@ucalgary.ca
 *
 * Modified from provided Assignment 4 - Boilerplate
 * @authors Copyright 2019 Lakin Wecker, Jeremy Hart, Andrew Owens and Others (see AUTHORS)
 */

#include "imgui_panel.hpp"

namespace imgui_panel {
	// default values
	bool showPanel = true;
	ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
	bool reset_view = false;
	int number_of_iterations_per_frame = 1;

	//Simulation settings
	ModelType selected_model_type = ModelType::MassOnSpring;
	std::map<ModelType, const char*> type_to_name_map = {
		  {ModelType::MassOnSpring,  "Mass On Spring"}
		, {ModelType::ChainPendulum, "Chain Pendulum"}
		, {ModelType::CubeOfJelly,   "Cube Of Jelly"}
		, {ModelType::HangingCloth,  "Hanging Cloth"}
		, {ModelType::Flag, "Flag in Wind"}
		, {ModelType::TableCloth, "Table Cloth"}
		, {ModelType::InextensibleRope, "Inextensible Rope"}
	};


	bool play_simulation = false;
	bool reset_simulation = false;
	bool step_simulation = false;
	float dt_simulation = 0.001f;

	// Simulation State
	bool valid_simulation = true;
	float t_simulation = 0.f;

	// custom stuff
	bool is_wireframe = false;
	glm::vec3 wind_velocity = {15.0f, 0.0f, 2.0f};
	float sd_value = 1.0;

	std::function<void(void)> draw = [](void) {
		if (showPanel && ImGui::Begin("Panel", &showPanel, ImGuiWindowFlags_MenuBar)) {
			ImGui::Spacing();
			ImGui::Separator();

			ImGui::ColorEdit3("Clear color", (float*)&clear_color);
			reset_view = ImGui::Button("Reset View");
			ImGui::SliderInt("Iterations Per Frame", &number_of_iterations_per_frame, 1, 100);

			ImGui::Spacing();
			ImGui::Separator();

			
			if (ImGui::BeginCombo("Model", type_to_name_map[selected_model_type])){
				for (const std::pair<ModelType, const char*> entry_pair : type_to_name_map){
					bool is_selected = (entry_pair.first == selected_model_type);
					if (ImGui::Selectable(entry_pair.second, is_selected))
						selected_model_type = entry_pair.first;
						
					if (is_selected)
						ImGui::SetItemDefaultFocus();
				}
				ImGui::EndCombo();
			}

			ImGui::Checkbox("Play Simulation", &play_simulation);
			reset_simulation = ImGui::Button("Reset Simulation");
			if (!play_simulation) {
				step_simulation = ImGui::Button("Step Simulation");
			}
			ImGui::DragFloat("Simulation dt (s)", &dt_simulation, 1.e-5f, 1.e-6f, 1.f, "%.6e");
			ImGui::Text("Simulation Time: %.6f s", t_simulation);
			ImGui::Text("Is simulation valid? %s", valid_simulation ? "YES" : "NO");

			ImGui::Spacing();
			ImGui::Separator();

			// Any simulation specific functions/IO
			switch (selected_model_type) {
			case ModelType::MassOnSpring: {
				
				// Maybe mass or spring constents (or gravity is funky)
			} break;
			case ModelType::ChainPendulum: {
				
				// ...
			} break;
			case ModelType::CubeOfJelly: {
				ImGui::Checkbox("Show Wireframe", &is_wireframe);
				// ...
			} break;
			case ModelType::HangingCloth: {
				ImGui::Checkbox("Show Wireframe", &is_wireframe);
				// ...
			} break;
			case ModelType::Flag:
			{
				ImGui::Checkbox("Show Wireframe", &is_wireframe);
				ImGui::DragFloat3("Wind Velocity ", (float*)&wind_velocity, 0.05f, -20.0f, 20.0f, "%.2f");
			} break;
			case ModelType::TableCloth:
			{
				ImGui::Checkbox("Show Wireframe", &is_wireframe);
			}
			break;
			case ModelType::InextensibleRope:
			{
				ImGui::DragFloat("DFTL Sdamping factor", &sd_value, 0.01f, 0.5f, 1.0f);
				ImGui::Checkbox("Show masses", &is_wireframe);
			}
			break;
			}

			ImGui::Spacing();
			ImGui::Separator();

			float frame_rate = ImGui::GetIO().Framerate;
			ImGui::Text("Application average %.3f ms/frame (%.1f FPS)",
				1000.0f / frame_rate, frame_rate);

			ImGui::Spacing();
			ImGui::Separator();

			ImGui::End();
		}
	};
} // namespace panel