/**
 * CPSC 587 W26 Assignment 4
 * @name Holden Holzer
 * @email holden.holzer@ucalgary.ca
 *
 * Modified from provided Assignment 4 - Boilerplate
 * @authors Copyright 2019 Lakin Wecker, Jeremy Hart, Andrew Owens and Others (see AUTHORS)
 */

#pragma once

#include <givio.h>
#include <givr.h>
#include <imgui/imgui.h>

// defaults for the single mass spring
#define MOS_IPF 10
#define MOS_dt 0.001

// defaults for the chain pendulum
#define CHP_IPF 10
#define CHP_dt 0.001

// defaults for the cube
#define JCU_IPF 4
#define JCU_dt 0.005

// defaults for the cloth
#define HCL_IPF 10
#define HCL_dt 0.005

// defaults for the flag
#define FLG_IPF 10
#define FLG_dt 0.005

// defaults for the table cloth
#define TBL_IPF 1
#define TBL_dt 0.01

// defaults for the inextensible rope
#define INR_IPF 30
#define INR_dt 0.001

// defaults for the inextensible rope

namespace imgui_panel {
	extern bool showPanel;
	extern ImVec4 clear_color;
	extern bool reset_view;
	extern int number_of_iterations_per_frame;

	// Selection Definition
	enum class ModelType {
		MassOnSpring,	//Part 1
		ChainPendulum,	//Part 2
		CubeOfJelly,	//Part 3
		HangingCloth,	//Part 4
		Flag,
		TableCloth,
		InextensibleRope
	};

	// Simulation settings
	extern ModelType selected_model_type;
	extern bool play_simulation;
	extern bool reset_simulation;
	extern bool step_simulation;
	extern float dt_simulation;

	// Simulation State
	extern bool valid_simulation;
	extern float t_simulation;

	// for cube of jelly and hanging cloth:
	extern bool is_wireframe;
	
	// for the flag
	extern glm::vec3 wind_velocity;

	// for the rope
	extern float sd_value;


	// lambda function
	extern std::function<void(void)> draw;
} // namespace panel