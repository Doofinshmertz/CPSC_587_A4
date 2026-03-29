/**
 * CPSC 587 W26 Assignment 4
 * @name Holden Holzer
 * @email holden.holzer@ucalgary.ca
 *
 * Modified from provided Assignment 4 - Boilerplate
 * @authors Copyright 2019 Lakin Wecker, Jeremy Hart, Andrew Owens and Others (see AUTHORS)
 */

#pragma once

#include <vector>
#include <givr.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/gtx/compatibility.hpp>
#include <glm/gtx/transform.hpp>


// for the chain of masses
#define CHAIN_LENGTH 16
#define LINK_MASS 1.0f
#define LINK_GAP 2.0f
#define CHAIN_Ks 1000.0f
#define CHAIN_kd 10.0f
#define CHAIN_ka 0.1f

// for the cube of jelly
#define CUBE_X 10
#define CUBE_Y 6
#define CUBE_Z 8
#define ELEMENT_SIZE 1.0f // the distance from one element to another
#define ELEMENT_MASS 1.0f
#define CUBE_ks 200.0f
#define CUBE_kd 1.0f
#define CUBE_Cdn 0.5f
#define CUBE_Cdt 0.05f
#define CUBE_rho 0.1f // cube has effective density of ELEMENT_SIZE / ELEMENT_MASS^3, so we want air density to be much less than that
#define CUBE_e 0.9f
#define CUBE_cf 1.2f // coefficient of friction of rubbery things is usually high


// for the Hanging cloth
#define CLOTH_X 48
#define CLOTH_Z 30
#define TILE_SIZE 1.0f
#define TILE_MASS 1.0f
#define CLOTH_ks 1000.0f
#define CLOTH_kd 1.0f
#define CLOTH_Cdn 0.5f
#define CLOTH_Cdt 0.05f
#define CLOTH_rho 0.4f
#define CLOTH_ka 0.005f

// for the flag
#define FLAG_X 32
#define FLAG_Y 20
#define FTILE_SIZE 1.0f
#define FTILE_MASS 1.0f
#define FLAG_ks 100.0f
#define FLAG_kd 0.1f
#define FLAG_Cdn 0.5f
#define FLAG_Cdt 0.05f
#define FLAG_rho 0.4f
#define FLAG_ka 0.00f

// for the Table Cloth
#define TABLE_X 80
#define TABLE_Z 80
#define TTILE_SIZE 0.3f
#define TTILE_MASS 0.3f
#define TABLE_ks 400.0f
#define TABLE_kd 0.1f
#define TABLE_Cdn 0.5f
#define TABLE_Cdt 0.05f
#define TABLE_rho 0.4f
#define TABLE_ka 0.1f
#define TABLE_EXTENT_X 7.0f
#define TABLE_EXTENT_Y 7.0f
#define TABLE_R 7.0f
#define TABLE_R2 TABLE_R*TABLE_R
#define TABLE_EXTENT_X2 TABLE_EXTENT_X*TABLE_EXTENT_X
#define TABLE_EXTENT_Y2 TABLE_EXTENT_Y*TABLE_EXTENT_Y
#define TABLE_e 0.1f
#define TABLE_cf 1.2f // coefficient of friction is set high so that the cloth does not slide of the table
#define REPULSION_FACT TTILE_MASS * 100.0f

// For the inextensible rope
#define ROPE_NUM 100 // number of elements for the inextensible rope
#define ROPE_SPACING 0.2f // the spacing in the rope
#define ROPE_MASS 1.0f // the mass of each element in the rope
#define ROPE_ka 0.1f // the viscous damping on the rope

//Helper
namespace glm {
	bool isallfinite(glm::vec3 v);
}

namespace simulation {
	namespace primatives {
		//Mass points used in all simulations
		struct Mass {
			bool fixed = false;
			float mass = 0.0; // the mass of the... mass
			float mass_inv = 0.0;
			float e = 0.f; // coefficient of restitution
			float cf = 0.f; // coefficient of friction
			glm::vec3 p = glm::vec3(0.f);
			glm::vec3 p_prev = glm::vec3(0.f);
			glm::vec3 correction = glm::vec3(0.f);
			glm::vec3 v = glm::vec3(0.f);
			glm::vec3 f = glm::vec3(0.f); // the current force to apply to this mass in the next update
			// setup a mass
			void SetupMass(bool _fixed, float _mass, glm::vec3 _p_init = glm::vec3(0.f), glm::vec3 _v_init = glm::vec3(0.f));
			bool isValid() const;
			void Update(float dt);
			//TO-DO: Modify this class to include certain desired quantities (mass, force, ...)
			//May even add functions! Such as integration ...
		};
		bool allValid(const std::vector<Mass>& masses);

		//Spring connections used in all simulations
		struct Spring {
			Mass* mass_a = nullptr;
			Mass* mass_b = nullptr;
			float ks = 0.0; // the spring constant
			float kd = 0.0; // the damping constant
			float r = 0.0; // the rest length
			float ka = 0.0; // linear motion damping coefficient (air damping, a realy simple version of air damping thats just linear motion damping)
			bool isValid() const;
			/**
			 * calculate the force of the spring on the two masses, then add these forces to the masses
			 */
			void ApplyForces(); 
			//TO-DO: Modify this class to include certain desired quantities (spring constants, rest length, ...)
			//May even add functions! Such as length, force, ...
		};
		bool allValid(const std::vector<Spring>& springs);

		//Face connections used (can just be a render primative or a simulation primatives for the bonus)
		struct Face {
			Mass* mass_a = nullptr;
			Mass* mass_b = nullptr;
			Mass* mass_c = nullptr;
			float cnd = 0.f; // coefficient of normal drag (pressure drag)
			float ctd = 0.f; // coefficient of tangential grag (skin friction drag)
			float rho = 0.f; // the air density in kg/m^3
			/**
			 * calculates the force of the air imparted on the surface
			 * @param u the free stream velocity (the velocity of the surrounding air, or "Wind" as it is sometimes called)
			 */
			void ApplyForces(glm::vec3 u = glm::vec3(0.f, 0.f, 0.f));

			bool isValid() const;
		};
		bool allValid(const std::vector<Face>& faces);
	} // namespace primatives

	namespace models {
		//If you want to use a different view, change this and the one in main
		using ModelViewContext = givr::camera::ViewContext<
			givr::camera::TurnTableCamera, 
			givr::camera::PerspectiveProjection
		>;
		// Abstract class used by all models
		class GenericModel {
		public:
			virtual void reset() = 0;
			virtual void step(float dt) = 0;
			virtual void render(const ModelViewContext& view) = 0;
			virtual bool isValid() const { return true; } // Don't HAVE to define
			virtual void setWireframe(bool _use_wireframe){return;} // used my the cloth and cube models 
		};

		//Model constructing a single spring
		class MassOnSpringModel : public GenericModel {
		public:
			MassOnSpringModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext& view);
			bool isValid() const;

			//Simulation Constants (you can re-assign values here from imgui)
			glm::vec3 g = { 0.f, -9.81f, 0.f };

		private:
			//Simulation Parts
			primatives::Mass mass_a;
			primatives::Mass mass_b;
			primatives::Spring spring;

			//Render
			givr::geometry::Sphere mass_geometry; 
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};

		//Model constructing a chain of springs
		class ChainPendulumModel : public GenericModel {
		public:
			ChainPendulumModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext& view);
			bool isValid() const;

			//Simulation Constants (you can re-assign values here from imgui)
			glm::vec3 g = { 0.f, -9.81f, 0.f };

		private:

			//Simulation Parts
			std::vector<primatives::Mass> masses;
			std::vector<primatives::Spring> springs;

			//Render
			givr::geometry::Sphere mass_geometry;
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};

		class CubeOfJellyModel : public GenericModel
		{
		public:
			CubeOfJellyModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext& view);
			bool isValid() const;
			void SolveCollision(); // assumes an infinate plane at y=0
			void setWireframe(bool _use_wireframe) override;
			bool is_wireframe = false; // set to switch to wireframe view

			glm::vec3 g = {0.f, -9.81f, 0.f};
			glm::vec3 start_p = {0.f, 10.0f, 0.f};
			// create the rotation matrix
			glm::mat4 start_rot = glm::rotate(glm::mat4(1.0f), glm::radians(60.0f), glm::vec3(0.9f, 0.3f, 0.f));

		private:

			void SetupFaces();
			void UpdateMesh();
			// Simulation parts
			std::vector<primatives::Mass> masses;
			std::vector<primatives::Spring> springs;
			std::vector<primatives::Face> faces;

			// Render cube of jelly 
			givr::geometry::TriangleSoup face_geometry;
			givr::style::Phong cube_style;
			givr::RenderContext<givr::geometry::TriangleSoup, givr::style::Phong> face_render;

			// for the ground
			givr::geometry::TriangleSoup ground_geometry;
			givr::style::Phong ground_style;
			givr::RenderContext<givr::geometry::TriangleSoup, givr::style::Phong> ground_render;
			
			// for wireframe view
			givr::geometry::Sphere mass_geometry;
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};

		class HangingClothModel : public GenericModel
		{
		public:
			HangingClothModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext &view);
			bool isValid() const;
			void setWireframe(bool _use_wireframe) override;
			bool is_wireframe = false; // set to switch to wireframe view
			glm::vec3 g = {0.f, -9.81f, 0.f};

		private:
			void SetupFaces();
			void UpdateMesh();
			// Simulation parts
			std::vector<primatives::Mass> masses;
			std::vector<primatives::Spring> springs;
			std::vector<primatives::Face> faces;

			// Render cube of jelly
			givr::geometry::TriangleSoup face_geometry;
			givr::style::Phong cube_style;
			givr::RenderContext<givr::geometry::TriangleSoup, givr::style::Phong> face_render;

			// for wireframe view
			givr::geometry::Sphere mass_geometry;
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};

		class FlagModel : public GenericModel
		{
		public:
			FlagModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext &view);
			bool isValid() const;
			void setWireframe(bool _use_wireframe) override;
			bool is_wireframe = false; // set to switch to wireframe view

			glm::vec3 wind = {15.0f, 0.0f, 2.0f};
			glm::vec3 g = {0.f, -9.81f, 0.f};

		private:
			void SetupFaces();
			void UpdateMesh();
			// Simulation parts
			std::vector<primatives::Mass> masses;
			std::vector<primatives::Spring> springs;
			std::vector<primatives::Face> faces;

			// Render cube of jelly
			givr::geometry::TriangleSoup face_geometry;
			givr::style::Phong cube_style;
			givr::RenderContext<givr::geometry::TriangleSoup, givr::style::Phong> face_render;

			// for wireframe view
			givr::geometry::Sphere mass_geometry;
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};

		class TableClothModel : public GenericModel
		{
		public:
			TableClothModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext &view);
			bool isValid() const;
			void setWireframe(bool _use_wireframe) override;
			void SolveCollision();
			bool is_wireframe = false; // set to switch to wireframe view

			glm::vec3 g = {0.f, -9.81f, 0.f};
			float start_y = 1.0f;

		private:
			void SetupFaces();
			void UpdateMesh();
			// Simulation parts
			std::vector<primatives::Mass> masses;
			std::vector<primatives::Spring> springs;
			std::vector<primatives::Face> faces;

			// Render cube of jelly
			givr::geometry::TriangleSoup face_geometry;
			givr::style::Phong cube_style;
			givr::RenderContext<givr::geometry::TriangleSoup, givr::style::Phong> face_render;

			// for the table
			givr::geometry::TriangleSoup ground_geometry;
			givr::style::Phong ground_style;
			givr::RenderContext<givr::geometry::TriangleSoup, givr::style::Phong> ground_render;

			// for wireframe view
			givr::geometry::Sphere mass_geometry;
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};

		class InextensibleRopeModel : public GenericModel
		{
		public:
			InextensibleRopeModel();
			void reset();
			void step(float dt);
			void render(const ModelViewContext &view);
			bool isValid() const;
			void setWireframe(bool _use_wireframe) override;
			bool is_wireframe = false; // set to switch to wireframe view

			glm::vec3 g = {0.f, -9.81f, 0.f};
			float start_y = 1.0f;
			float sd_value = 1.0f;

		private:
			void UpdatePositions();
			// Simulation parts
			std::vector<primatives::Mass> masses;

			// for wireframe view
			givr::geometry::Sphere mass_geometry;
			givr::style::Phong mass_style;
			givr::InstancedRenderContext<givr::geometry::Sphere, givr::style::Phong> mass_render;

			givr::geometry::MultiLine spring_geometry;
			givr::style::LineStyle spring_style;
			givr::RenderContext<givr::geometry::MultiLine, givr::style::LineStyle> spring_render;
		};
		// TO-DO: Fully implements the last two using the scheme provided above
		//class CubeOfJellyModel : public GenericModel {...}; //should be at least 4 in each direction
		//class HangingClothModel : public GenericModel {...}; //should be at least 8 in each direction

	} // namespace models
} // namespace simulation