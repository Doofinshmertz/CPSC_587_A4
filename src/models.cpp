/**
 * CPSC 587 W26 Assignment 4
 * @name Holden Holzer
 * @email holden.holzer@ucalgary.ca
 *
 * Modified from provided Assignment 4 - Boilerplate
 * @authors Copyright 2019 Lakin Wecker, Jeremy Hart, Andrew Owens and Others (see AUTHORS)
 */

#include "models.hpp"

namespace glm {
	bool isallfinite(glm::vec3 v) { return glm::all(glm::isfinite(v)); }
}

namespace simulation {
	namespace primatives {

		bool Mass::isValid() const { return glm::isallfinite(p) && (fixed || glm::isallfinite(v)); } // velocity only matters if it's not fixed (logically)
		bool allValid(const std::vector<Mass>& masses) {
			return std::all_of(masses.begin(), masses.end(), [](const Mass& mass) { return mass.isValid(); });
		}

		void Mass::SetupMass(bool _fixed, float _mass, glm::vec3 _p_init, glm::vec3 _v_init)
		{
			fixed = _fixed;
			mass = _mass;
			mass_inv = _mass;
			p = _p_init;
			v = _v_init;
		}

		void Mass::Update(float dt)
		{
			// don't update if fixed
			if(fixed){return;}
			// calculate the next velocity
			v = v + f * mass_inv * dt;
			// calculate the next position
			p_prev = p;
			p = p + v*dt;
			// reset force to zero
			f = glm::vec3(0.f, 0.f, 0.f);
		}

		bool Spring::isValid() const { return mass_a && mass_b; }
		bool allValid(const std::vector<Spring>& springs) {
			return std::all_of(springs.begin(), springs.end(), [](const Spring& spring) { return spring.isValid(); });
		}

		void Spring::ApplyForces()
		{
			// get the direction displacement vector between masses A and B
			glm::vec3 s = mass_a->p - mass_b->p;
			// calculate the relative velocity differenct between the two masses
			glm::vec3 vdiff = mass_a->v - mass_b->v;
			// the length of the displacement vector
			float dist = glm::length(s);
			// the normal vector
			glm::vec3 sn = s / dist;
			
			// calculate the spring force on A
			glm::vec3 Fas = (-ks) * (dist - r) *sn;
			// calculate the damping force on A
			glm::vec3 Fad = (-kd) * glm::dot(vdiff, sn) * sn;

			// add the velocities together
			Fas += Fad;

			// set the forces on the masses (and add linear damping
			mass_a->f += Fas - ka*mass_a->v;
			mass_b->f += -Fas - ka*mass_b->v;
		}

		bool Face::isValid() const { return mass_a && mass_b && mass_c; }
		bool allValid(const std::vector<Face>& faces) {
			return std::all_of(faces.begin(), faces.end(), [](const Face& face) { return face.isValid(); });
		}

		void Face::ApplyForces(glm::vec3 u)
		{
			// first calculate the normal to the surface
			glm::vec3 b_a = mass_b->p - mass_a->p;
			glm::vec3 c_a = mass_c->p - mass_a->p;
			glm::vec3 norm = glm::cross(b_a, c_a);
			// the area of the triangle
			float area = glm::length(norm)*0.5f;
			// normalize the normal
			norm = norm / (area*2.0f);

			// get the the relative velocity (free stream velocity - average velocity of the 3 points)
			glm::vec3 v = u - (mass_a->v + mass_b->v + mass_c->v) * 0.33333333f;
			
			// get the velocity normal to the surface
			glm::vec3 vn = glm::dot(v, norm) * norm;
			// get the velocity tangent to the surface
			glm::vec3 vt = v - vn;
			// get the magnitude of velocity vector
			float vm = glm::length(v);

			// the force in the normal direction
			glm::vec3 Fn = area * cnd * rho * vm * vn;
			// the force in the tangent direction 
			glm::vec3 Ft = area * ctd * rho * vm * vt;
			// the total force to apply to each point
			Ft = (Ft + Fn)*0.333333f;
			mass_a->f += Ft;
			mass_b->f += Ft;
		}

	}// namespace primatives

	namespace models {
		//////////////////////////////////////////////////
		////            MassOnSpringModel             ////----------------------------------------------------------
		//////////////////////////////////////////////////

		MassOnSpringModel::MassOnSpringModel()
			: mass_geometry(givr::geometry::Radius(0.2f))
			, mass_style(givr::style::Colour(1.f, 0.f, 1.f), givr::style::LightPosition(100.f, 100.f, 100.f))
			, spring_geometry()
			, spring_style(givr::style::Colour(1.f, 0.f, 1.f))
		{
			// Link up (Static elements)

			mass_a.SetupMass(true, 1.0);
			mass_b.SetupMass(false, 1.0, glm::vec3(0.f, -10.0f, 0.f));

			spring.mass_a = &mass_a;
			spring.mass_b = &mass_b;
			spring.ks = 30.0;
			spring.kd = 0.5;
			spring.r = 5.0;
			spring.ka = 0.0f; // no air damping

			// Reset Dynamic elements
			reset();

			// Render
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);
		}

		void MassOnSpringModel::reset() {
			//As you add quantities to the primatives, they should be set here.
			mass_a.SetupMass(true, 1.0);
			mass_b.SetupMass(false, 1.0, glm::vec3(0.f, -10.0f, 0.f));
			//This model can start vertical and be just a spring in the y direction only (like currently set up)
		}

		void MassOnSpringModel::step(float dt) {

			// set to gravity force initialy
			mass_b.f = g * mass_b.mass;

			// applly the spring forces to the mass
			spring.ApplyForces();
			
			// update the mass postion
			mass_b.Update(dt);
		}

		void MassOnSpringModel::render(const ModelViewContext& view) {
			using namespace givr::geometry; // We use this alot in these functions
			//Add Mass render
			givr::addInstance(mass_render, glm::translate(mass_a.p));
			givr::addInstance(mass_render, glm::translate(mass_b.p));

			//Clear and add springs
			spring_geometry.segments().clear();
			spring_geometry.push_back(Line(Point1(spring.mass_a->p), Point2(spring.mass_b->p)));
			givr::updateRenderable(spring_geometry, spring_style, spring_render);

			//Render
			givr::style::draw(mass_render, view);
			givr::style::draw(spring_render, view);
		}

		bool MassOnSpringModel::isValid() const {
			return spring.isValid() && mass_a.isValid() && mass_b.isValid() && glm::isallfinite(g);
		}

		//////////////////////////////////////////////////
		////           ChainPendulumModel             ////----------------------------------------------------------
		//////////////////////////////////////////////////

		ChainPendulumModel::ChainPendulumModel() 
			: mass_geometry(givr::geometry::Radius(0.2f))
			, mass_style(givr::style::Colour(1.f, 0.f, 1.f), givr::style::LightPosition(100.f, 100.f, 100.f))
			, spring_geometry()
			, spring_style(givr::style::Colour(1.f, 0.f, 1.f))
		{
			//TODO: This chain should be at least ***10*** links long!
			//Link up (Static elements)

			// setup the masses
			masses.resize(CHAIN_LENGTH);
			// set the initial positions to the correct positions
			for(int i = 0; i < CHAIN_LENGTH; i++)
			{
				glm::vec3 p = glm::vec3(float(i)*LINK_GAP, 0.0f, 0.0f);
				masses[i].SetupMass(false, LINK_MASS, p);
			}
			// fix one end of the chain
			masses[0].fixed = true;


			// setup the springs
			springs.resize(CHAIN_LENGTH - 1);
			// connect all the springs
			for(int i = 0; i < CHAIN_LENGTH - 1; i++)
			{
				springs[i].mass_a = &masses[i];
				springs[i].mass_b = &masses[i+1];
				springs[i].ks = CHAIN_Ks;
				springs[i].kd = CHAIN_kd;
				springs[i].r = LINK_GAP;
				springs[i].ka = CHAIN_ka;
			}
			
			//Reset Dynamic elements
			reset();

			// Render
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);
		}

		void ChainPendulumModel::reset() {
			// As you add quantities to the primatives, they should be set here.
			//  set the initial positions to the correct positions
			for (int i = 1; i < CHAIN_LENGTH; i++)
			{
				glm::vec3 p = glm::vec3(float(i) * LINK_GAP, 0.0f, 0.0f);
				masses[i].SetupMass(false, LINK_MASS, p);
			}
			//The model should start non-vertical so we can see swaying action
		}

		void ChainPendulumModel::step(float dt) {
			// loop through each spring and apply spring forces
			for(int i = 0; i < springs.size(); i++)
			{
				springs[i].ApplyForces();
			}

			// update the velocity and position of each mass
			for(int i = 1; i < masses.size(); i++)
			{
				masses[i].f += g * masses[i].mass;
				masses[i].Update(dt);
			}
		}

		void ChainPendulumModel::render(const ModelViewContext& view) {
			using namespace givr::geometry; // We use this alot in these functions
			//Add Mass render
			for (const primatives::Mass& mass : masses) {
				givr::addInstance(mass_render, glm::translate(mass.p));
			}

			//Clear and add springs
			spring_geometry.segments().clear();
			for (const primatives::Spring& spring : springs) {
				spring_geometry.push_back(
					Line(Point1(spring.mass_a->p), Point2(spring.mass_b->p))
				);
			}
			givr::updateRenderable(spring_geometry, spring_style, spring_render);

			//Render
			givr::style::draw(mass_render, view);
			givr::style::draw(spring_render, view);
		}

		bool ChainPendulumModel::isValid() const {
			return primatives::allValid(masses) && primatives::allValid(springs) && glm::isallfinite(g);
		}


		//////////////////////////////////////////////////
		////           CubeOfJelly Model             ////----------------------------------------------------------
		//////////////////////////////////////////////////

		CubeOfJellyModel::CubeOfJellyModel()
			: mass_geometry(givr::geometry::Radius(0.1f)), 
			mass_style(givr::style::Colour(1.f, 0.f, 0.f), 
			givr::style::LightPosition(100.f, 100.f, 100.f)), 
			spring_geometry(), spring_style(givr::style::Colour(0.f, 1.f, 0.f)),
			face_geometry(),
			cube_style(givr::style::Colour(1.0f, 0.0f, 1.0f), givr::style::LightPosition(100.f, 100.f, 100.f)),
			ground_geometry(), 
			ground_style(givr::style::Colour(0.3f, 0.3f, 0.3f), givr::style::LightPosition(100.f, 100.f, 100.f))
		{
			
			// setup the masses
			masses.resize(CUBE_X*CUBE_Y*CUBE_Z);
			for(size_t x = 0; x < CUBE_X; x++)
			{
				for(size_t y = 0; y < CUBE_Y; y++)
				{
					size_t base_index = x*CUBE_Y*CUBE_Z + y*CUBE_Z;
			
					for(size_t z = 0; z < CUBE_Z; z++)
					{
						float px = float(x) * ELEMENT_SIZE;
						float py = float(y) * ELEMENT_SIZE;
						float pz = float(z) * ELEMENT_SIZE;

						glm::vec4 p4 = start_rot * glm::vec4(px, py, pz, 0.f);
						
						glm::vec3 p = glm::vec3(p4.x, p4.y, p4.z) + start_p;
						masses[base_index + z].SetupMass(false, ELEMENT_MASS, p);
						masses[base_index+z].e = CUBE_e;
						masses[base_index+z].cf = CUBE_cf;
					}
				}
			}
			

			SetupFaces();
		

			// setup the springs
			// calculate the scanning radius required to detect elements that are one element length in all axes away from the current
			float R = 2.4* ELEMENT_SIZE;
			for(size_t i = 0; i < masses.size(); i++)
			{
				for(size_t j = i+1; j < masses.size(); j++)
				{
					// calculate the distance between elements i and j
					float dist = glm::length(masses[i].p - masses[j].p);

					// if this is less than the scanning radius then add a spring
					if(dist < R)
					{
						primatives::Spring spring;
						spring.r = dist;
						spring.ks = CUBE_ks;
						spring.kd = CUBE_kd;
						spring.mass_a = &masses[i];
						spring.mass_b = &masses[j];
						springs.push_back(spring);
					}
				}
			}
			
			std::cout << "there are " << springs.size() << " springs\n";

			// setup the ground
			ground_geometry.triangles().clear();
			ground_geometry.push_back(
				givr::geometry::Triangle(
				givr::geometry::Point1(glm::vec3(20.f, 0.f, 20.f)),
				givr::geometry::Point2(glm::vec3(20.f, 0.f, -20.f)),
				givr::geometry::Point3(glm::vec3(-20.f, 0.f, 20.f)))
			);
			
			ground_geometry.push_back(
				givr::geometry::Triangle(
					givr::geometry::Point1(glm::vec3(-20.f, 0.f, -20.f)),
					givr::geometry::Point2(glm::vec3(20.f, 0.f, -20.f)),
					givr::geometry::Point3(glm::vec3(-20.f, 0.f, 20.f))));
			

			// create renderable
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);

			ground_render = givr::createRenderable(ground_geometry, ground_style);
			face_render   = givr::createRenderable(face_geometry, cube_style);
		}

		void CubeOfJellyModel::reset()
		{
			// As you add quantities to the primatives, they should be set here.
			//  set the initial positions to the correct positions
			// setup the masses
			masses.resize(CUBE_X * CUBE_Y * CUBE_Z);
			for (size_t x = 0; x < CUBE_X; x++)
			{
				for (size_t y = 0; y < CUBE_Y; y++)
				{
					size_t base_index = x * CUBE_Y * CUBE_Z + y * CUBE_Z;

					for (size_t z = 0; z < CUBE_Z; z++)
					{
						float px = float(x) * ELEMENT_SIZE;
						float py = float(y) * ELEMENT_SIZE;
						float pz = float(z) * ELEMENT_SIZE;

						glm::vec4 p4 = start_rot * glm::vec4(px, py, pz, 0.f);

						glm::vec3 p = glm::vec3(p4.x, p4.y, p4.z) + start_p;
						masses[base_index + z].SetupMass(false, ELEMENT_MASS, p);
					}
				}
			}
			// The model should start non-vertical so we can see swaying action
		}

		void CubeOfJellyModel::step(float dt)
		{
			// loop through each spring and apply spring forces
			for (int i = 0; i < springs.size(); i++)
			{
				springs[i].ApplyForces();
			}

			for(size_t i = 0; i < faces.size(); i++)
			{
				faces[i].ApplyForces();
			}

			// update the velocity and position of each mass
			for (int i = 0; i < masses.size(); i++)
			{
				masses[i].f += g * masses[i].mass;
				masses[i].Update(dt);
			}

			// solve the collisions
			SolveCollision();
		}

		void CubeOfJellyModel::SolveCollision()
		{
			// loop through every mass and check for collision with the ground

			// collision normal already known:
			glm::vec3 c_norm = glm::vec3(0.f, 1.f, 0.f);

			for(size_t i = 0; i < masses.size(); i++)
			{
				// collision detection if bellow the y=0 plane
				if(masses[i].p.y <= 0.0f)
				{
					// get the velocity magnitude normal to the collision
					float vnm = glm::dot(masses[i].v, c_norm);
					glm::vec3 vn = vnm*c_norm;
					// get the velocity tangent to the collision
					glm::vec3 vt = masses[i].v - vn;
					float vtm = glm::length(vt);

					// the new velocity in the normal direction
					vnm = -(masses[i].e) * vnm;
					vn = c_norm * vnm;

					// the new velocity magnitude in the tangent direction
					// this simulates friction
					vtm = 1.0f - ((masses[i].cf * vnm) / vtm);
					// if less than zero just set to zero
					// this ensures that an object can fully stop 
					if(vtm < 0.f)
					{
						vtm = 0.f;
					}

					vt = vt*vtm;

					masses[i].v = vt + vn;

					glm::vec3 pn = glm::dot(masses[i].p, c_norm) * c_norm;
					masses[i].p = masses[i].p - pn;
				}
			} 

		}
		void CubeOfJellyModel::render(const ModelViewContext &view)
		{
			using namespace givr::geometry; // We use this alot in these functions

		
			// only create wireframe if wireframe is set to true
			if(is_wireframe)
			{
				// Add Mass render
				for (const primatives::Mass &mass : masses)
				{
					givr::addInstance(mass_render, glm::translate(mass.p));
				}

				// Clear and add springs
				spring_geometry.segments().clear();
				for (const primatives::Spring &spring : springs)
				{
					spring_geometry.push_back(
						Line(Point1(spring.mass_a->p), Point2(spring.mass_b->p)));
				}

				givr::updateRenderable(spring_geometry, spring_style, spring_render);

				// Render
				givr::style::draw(mass_render, view);
				givr::style::draw(spring_render, view);
			}
			else
			{
				
				UpdateMesh();
				

				givr::updateRenderable(face_geometry, cube_style, face_render);
				// render the mesh
				givr::style::draw(face_render, view);
			}

			
			givr::style::draw(ground_render, view);
		}

		bool CubeOfJellyModel::isValid() const
		{
			return primatives::allValid(masses) && primatives::allValid(springs) && glm::isallfinite(g);
		}

		void CubeOfJellyModel::SetupFaces()
		{
			faces.clear();
			// setup the faces
			// x faces
			size_t xp_base = (CUBE_X - 1) * CUBE_Y * CUBE_Z;
			size_t xn_base = 0;
			for (size_t z = 0; z < CUBE_Z - 1; z++)
			{

				for (size_t y = 0; y < CUBE_Y - 1; y++)
				{
					// positive and negative faces
					primatives::Face pface1;
					primatives::Face pface2;
					primatives::Face nface1;
					primatives::Face nface2;

					pface1.mass_a = &masses[xp_base + y * CUBE_Z + z];
					pface1.mass_b = &masses[xp_base + y * CUBE_Z + (z + 1)];
					pface1.mass_c = &masses[xp_base + (y + 1) * CUBE_Z + (z + 1)];

					pface2.mass_a = &masses[xp_base + (y + 1) * CUBE_Z + (z + 1)];
					pface2.mass_b = &masses[xp_base + (y + 1) * CUBE_Z + (z)];
					pface2.mass_c = &masses[xp_base + y * CUBE_Z + z];

					nface1.mass_c = &masses[xn_base + y * CUBE_Z + z];
					nface1.mass_b = &masses[xn_base + y * CUBE_Z + (z + 1)];
					nface1.mass_a = &masses[xn_base + (y + 1) * CUBE_Z + (z + 1)];

					nface2.mass_c = &masses[xn_base + (y + 1) * CUBE_Z + (z + 1)];
					nface2.mass_b = &masses[xn_base + (y + 1) * CUBE_Z + (z)];
					nface2.mass_a = &masses[xn_base + y * CUBE_Z + z];

					faces.push_back(pface1);
					faces.push_back(pface2);
					faces.push_back(nface1);
					faces.push_back(nface2);
				}
			}

			// y faces
			size_t yp = CUBE_Y - 1;
			size_t yn = 0;
			for (size_t x = 0; x < CUBE_X - 1; x++)
			{

				for (size_t z = 0; z < CUBE_Z - 1; z++)
				{
					// positive and negative faces
					primatives::Face pface1;
					primatives::Face pface2;
					primatives::Face nface1;
					primatives::Face nface2;

					pface1.mass_a = &masses[x * CUBE_Z * CUBE_Y + yp * CUBE_Z + z];
					pface1.mass_b = &masses[x * CUBE_Z * CUBE_Y + yp * CUBE_Z + (z + 1)];
					pface1.mass_c = &masses[(x + 1) * CUBE_Z * CUBE_Y + yp * CUBE_Z + (z + 1)];

					pface2.mass_a = &masses[(x + 1) * CUBE_Z * CUBE_Y + yp * CUBE_Z + (z + 1)];
					pface2.mass_b = &masses[(x + 1) * CUBE_Z * CUBE_Y + yp * CUBE_Z + z];
					pface2.mass_c = &masses[x * CUBE_Z * CUBE_Y + yp * CUBE_Z + z];

					nface1.mass_c = &masses[x * CUBE_Z * CUBE_Y + yn * CUBE_Z + z];
					nface1.mass_b = &masses[x * CUBE_Z * CUBE_Y + yn * CUBE_Z + (z + 1)];
					nface1.mass_a = &masses[(x + 1) * CUBE_Z * CUBE_Y + yn * CUBE_Z + (z + 1)];

					nface2.mass_c = &masses[(x + 1) * CUBE_Z * CUBE_Y + yn * CUBE_Z + (z + 1)];
					nface2.mass_b = &masses[(x + 1) * CUBE_Z * CUBE_Y + yn * CUBE_Z + z];
					nface2.mass_a = &masses[x * CUBE_Z * CUBE_Y + yn * CUBE_Z + z];

					faces.push_back(pface1);
					faces.push_back(pface2);
					faces.push_back(nface1);
					faces.push_back(nface2);
				}
			}

			// z faces
			size_t zp = CUBE_Z - 1;
			size_t zn = 0;
			for (size_t x = 0; x < CUBE_X - 1; x++)
			{
				for (size_t y = 0; y < CUBE_Y - 1; y++)
				{
					// positive and negative faces
					primatives::Face pface1;
					primatives::Face pface2;
					primatives::Face nface1;
					primatives::Face nface2;

					pface1.mass_a = &masses[x * CUBE_Z * CUBE_Y + y * CUBE_Z + zp];
					pface1.mass_b = &masses[(x + 1) * CUBE_Z * CUBE_Y + y * CUBE_Z + zp];
					pface1.mass_c = &masses[(x + 1) * CUBE_Z * CUBE_Y + (y + 1) * CUBE_Z + zp];

					pface2.mass_a = &masses[(x + 1) * CUBE_Z * CUBE_Y + (y + 1) * CUBE_Z + zp];
					pface2.mass_b = &masses[x * CUBE_Z * CUBE_Y + (y+1) * CUBE_Z + zp];
					pface2.mass_c = &masses[x * CUBE_Z * CUBE_Y + y * CUBE_Z + zp];

					nface1.mass_c = &masses[x * CUBE_Z * CUBE_Y + y * CUBE_Z + zn];
					nface1.mass_b = &masses[(x + 1) * CUBE_Z * CUBE_Y + y * CUBE_Z + zn];
					nface1.mass_a = &masses[(x + 1) * CUBE_Z * CUBE_Y + (y + 1) * CUBE_Z + zn];

					nface2.mass_c = &masses[(x + 1) * CUBE_Z * CUBE_Y + (y + 1) * CUBE_Z + zn];
					nface2.mass_b = &masses[x * CUBE_Z * CUBE_Y + (y+1) * CUBE_Z + zn];
					nface2.mass_a = &masses[x * CUBE_Z * CUBE_Y + y * CUBE_Z + zn];

					faces.push_back(pface1);
					faces.push_back(pface2);
					faces.push_back(nface1);
					faces.push_back(nface2);
				}
			}


			// update the faces areodynamic properties
			for(size_t i = 0; i < faces.size(); i++)
			{
				faces[i].cnd = CUBE_Cdn;
				faces[i].ctd = CUBE_Cdt;
				faces[i].rho = CUBE_rho;
			}
		}

		void CubeOfJellyModel::UpdateMesh()
		{
			
			face_geometry.triangles().clear();
			

			for(size_t i = 0; i < faces.size(); i++)
			{
				face_geometry.push_back(
					givr::geometry::Triangle(
						givr::geometry::Point1(glm::vec3(faces[i].mass_a->p)),
						givr::geometry::Point2(glm::vec3(faces[i].mass_b->p)),
						givr::geometry::Point3(glm::vec3(faces[i].mass_c->p))
				));
			}
		}

		void CubeOfJellyModel::setWireframe(bool _use_wireframe)
		{
			is_wireframe = _use_wireframe;
		}

		//////////////////////////////////////////////////
		////           Hanging Cloth Model             ////----------------------------------------------------------
		//////////////////////////////////////////////////

		HangingClothModel::HangingClothModel()
			: mass_geometry(givr::geometry::Radius(0.2f)),
			  mass_style(givr::style::Colour(1.f, 0.f, 0.f),
						 givr::style::LightPosition(100.f, 100.f, 100.f)),
			  spring_geometry(), spring_style(givr::style::Colour(0.f, 1.f, 0.f)),
			  face_geometry(),
			  cube_style(givr::style::Colour(1.0f, 0.0f, 1.0f), givr::style::LightPosition(100.f, 100.f, 100.f))
		{

			// setup the masses
			masses.resize(CLOTH_X*CLOTH_Z);
			for (size_t x = 0; x < CLOTH_X; x++)
			{
				size_t base_index = x* CLOTH_Z;
				for (size_t z = 0; z < CLOTH_Z; z++)
				{
					float px = float(x) * TILE_SIZE;
					float pz = float(z) * TILE_SIZE;

					glm::vec3 p = glm::vec3(px, 0.f, pz);
					masses[base_index + z].SetupMass(false, TILE_MASS, p);
				}
			}
			// fix two of the corners
			masses[0].fixed = true;
			masses[CLOTH_Z-1].fixed = true;

			SetupFaces();

			// setup the springs
			// calculate the scanning radius required to detect elements that are one element length in all axes away from the current
			float R = 2.4 * TILE_SIZE;
			for (size_t i = 0; i < masses.size(); i++)
			{
				for (size_t j = i + 1; j < masses.size(); j++)
				{
					// calculate the distance between elements i and j
					float dist = glm::length(masses[i].p - masses[j].p);

					// if this is less than the scanning radius then add a spring
					if (dist < R)
					{
						primatives::Spring spring;
						spring.r = dist;
						spring.ks = CLOTH_ks;
						spring.kd = CLOTH_kd;
						spring.mass_a = &masses[i];
						spring.mass_b = &masses[j];
						spring.ka = CLOTH_ka;
						springs.push_back(spring);
					}
				}
			}

			std::cout << "there are " << springs.size() << " springs\n";

			// create renderable
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);
			face_render = givr::createRenderable(face_geometry, cube_style);
		}

		void HangingClothModel::reset()
		{
			// As you add quantities to the primatives, they should be set here.
			//  set the initial positions to the correct positions
			// setup the masses
			masses.resize(CLOTH_X * CLOTH_Z);
			for (size_t x = 0; x < CLOTH_X; x++)
			{
				size_t base_index = x * CLOTH_Z;
				for (size_t z = 0; z < CLOTH_Z; z++)
				{
					float px = float(x) * TILE_SIZE;
					float pz = float(z) * TILE_SIZE;

					glm::vec3 p = glm::vec3(px, 0.f, pz);
					masses[base_index + z].SetupMass(false, TILE_MASS, p);
				}
			}
			// fix two of the corners
			masses[0].fixed = true;
			masses[CLOTH_Z - 1].fixed = true;
			// The model should start non-vertical so we can see swaying action
		}

		void HangingClothModel::step(float dt)
		{
			// loop through each spring and apply spring forces
			for (int i = 0; i < springs.size(); i++)
			{
				springs[i].ApplyForces();
			}

			// update the velocity and position of each mass
			for (int i = 0; i < masses.size(); i++)
			{
				masses[i].f += g * masses[i].mass;
				masses[i].Update(dt);
			}
		}

		void HangingClothModel::render(const ModelViewContext &view)
		{
			using namespace givr::geometry; // We use this alot in these functions

			// add the two fixed points to the mass geometry
			givr::addInstance(mass_render, glm::translate(masses[0].p));
			givr::addInstance(mass_render, glm::translate(masses[CLOTH_Z-1].p));
			// only create wireframe if wireframe is set to true
			if (is_wireframe)
			{
				// Add Mass render
				for (const primatives::Mass &mass : masses)
				{
					givr::addInstance(mass_render, glm::translate(mass.p));
				}

				// Clear and add springs
				spring_geometry.segments().clear();
				for (const primatives::Spring &spring : springs)
				{
					spring_geometry.push_back(
						Line(Point1(spring.mass_a->p), Point2(spring.mass_b->p)));
				}

				givr::updateRenderable(spring_geometry, spring_style, spring_render);

				// Render
				givr::style::draw(spring_render, view);
			}
			else
			{

				UpdateMesh();

				givr::updateRenderable(face_geometry, cube_style, face_render);
				// render the mesh
				givr::style::draw(face_render, view);
			}
			givr::style::draw(mass_render, view);
		}

		bool HangingClothModel::isValid() const
		{
			return primatives::allValid(masses) && primatives::allValid(springs) && glm::isallfinite(g);
		}

		void HangingClothModel::SetupFaces()
		{
			faces.clear();

			// y faces
			for (size_t x = 0; x < CLOTH_X - 1; x++)
			{
				for (size_t z = 0; z < CLOTH_Z - 1; z++)
				{
					// positive and negative faces
					primatives::Face pface1;
					primatives::Face pface2;

					pface1.mass_a = &masses[x * CLOTH_Z + z];
					pface1.mass_b = &masses[x * CLOTH_Z + (z + 1)];
					pface1.mass_c = &masses[(x + 1) * CLOTH_Z + (z + 1)];

					pface2.mass_a = &masses[(x + 1) * CLOTH_Z + (z + 1)];
					pface2.mass_b = &masses[(x + 1) * CLOTH_Z + z];
					pface2.mass_c = &masses[x * CLOTH_Z + z];

					faces.push_back(pface1);
					faces.push_back(pface2);
				}
			}


			// update the faces areodynamic properties
			for (size_t i = 0; i < faces.size(); i++)
			{
				faces[i].cnd = CLOTH_Cdn;
				faces[i].ctd = CLOTH_Cdt;
				faces[i].rho = CLOTH_rho;
			}
		}

		void HangingClothModel::UpdateMesh()
		{

			face_geometry.triangles().clear();

			for (size_t i = 0; i < faces.size(); i++)
			{
				face_geometry.push_back(
					givr::geometry::Triangle(
						givr::geometry::Point1(glm::vec3(faces[i].mass_a->p)),
						givr::geometry::Point2(glm::vec3(faces[i].mass_b->p)),
						givr::geometry::Point3(glm::vec3(faces[i].mass_c->p))));
			}
		}

		void HangingClothModel::setWireframe(bool _use_wireframe)
		{
			is_wireframe = _use_wireframe;
		}

		//////////////////////////////////////////////////
		////           Flag Model             ////----------------------------------------------------------
		//////////////////////////////////////////////////

		FlagModel::FlagModel()
			: mass_geometry(givr::geometry::Radius(0.2f)),
			  mass_style(givr::style::Colour(1.f, 0.f, 0.f),
						 givr::style::LightPosition(100.f, 100.f, 100.f)),
			  spring_geometry(), spring_style(givr::style::Colour(0.f, 1.f, 0.f)),
			  face_geometry(),
			  cube_style(givr::style::Colour(1.0f, 0.0f, 1.0f), givr::style::LightPosition(100.f, 100.f, 100.f))
		{

			// setup the masses
			masses.resize(FLAG_X * FLAG_Y);
			for (size_t x = 0; x < FLAG_X; x++)
			{
				size_t base_index = x * FLAG_Y;
				for (size_t y = 0; y < FLAG_Y; y++)
				{
					float px = float(x) * FTILE_SIZE;
					float py = float(y) * FTILE_SIZE;

					glm::vec3 p = glm::vec3(px, py, 0.f);
					masses[base_index + y].SetupMass(false, FTILE_MASS, p);
				}
			}
			// fix the positive x edge
			for(size_t y = 0; y < FLAG_Y; y++)
			{
				masses[y].fixed = true;
			}

			SetupFaces();

			// setup the springs
			// calculate the scanning radius required to detect elements that are one element length in all axes away from the current
			float R = 2.4 * FTILE_SIZE;
			for (size_t i = 0; i < masses.size(); i++)
			{
				for (size_t j = i + 1; j < masses.size(); j++)
				{
					// calculate the distance between elements i and j
					float dist = glm::length(masses[i].p - masses[j].p);

					// if this is less than the scanning radius then add a spring
					if (dist < R)
					{
						primatives::Spring spring;
						spring.r = dist;
						spring.ks = CLOTH_ks;
						spring.kd = CLOTH_kd;
						spring.mass_a = &masses[i];
						spring.mass_b = &masses[j];
						spring.ka = CLOTH_ka;
						springs.push_back(spring);
					}
				}
			}

			std::cout << "there are " << springs.size() << " springs\n";

			// create renderable
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);
			face_render = givr::createRenderable(face_geometry, cube_style);
		}

		void FlagModel::reset()
		{
			// As you add quantities to the primatives, they should be set here.
			//  set the initial positions to the correct positions
			// setup the masses
			masses.resize(FLAG_X * FLAG_Y);
			for (size_t x = 0; x < FLAG_X; x++)
			{
				size_t base_index = x * FLAG_Y;
				for (size_t y = 0; y < FLAG_Y; y++)
				{
					float px = float(x) * FTILE_SIZE;
					float py = float(y) * FTILE_SIZE;

					glm::vec3 p = glm::vec3(px, py, 0.f);
					masses[base_index + y].SetupMass(false, FTILE_MASS, p);
				}
			}
			// fix the positive x edge
			for (size_t y = 0; y < FLAG_Y; y++)
			{
				masses[y].fixed = true;
			}
			// The model should start non-vertical so we can see swaying action
		}

		void FlagModel::step(float dt)
		{
			// loop through each spring and apply spring forces
			for (int i = 0; i < springs.size(); i++)
			{
				springs[i].ApplyForces();
			}

			for(size_t i = 0; i < faces.size(); i++)
			{
				faces[i].ApplyForces(wind);
			}

			// update the velocity and position of each mass
			for (int i = 0; i < masses.size(); i++)
			{
				masses[i].f += g * masses[i].mass;
				masses[i].Update(dt);
			}
		}

		void FlagModel::render(const ModelViewContext &view)
		{
			using namespace givr::geometry; // We use this alot in these functions

			// add the two fixed endpoings points to the mass geometry
			givr::addInstance(mass_render, glm::translate(masses[0].p));
			givr::addInstance(mass_render, glm::translate(masses[FLAG_Y - 1].p));
			// only create wireframe if wireframe is set to true
			if (is_wireframe)
			{
				// Add Mass render
				for (const primatives::Mass &mass : masses)
				{
					givr::addInstance(mass_render, glm::translate(mass.p));
				}

				// Clear and add springs
				spring_geometry.segments().clear();
				for (const primatives::Spring &spring : springs)
				{
					spring_geometry.push_back(
						Line(Point1(spring.mass_a->p), Point2(spring.mass_b->p)));
				}

				givr::updateRenderable(spring_geometry, spring_style, spring_render);

				// Render
				givr::style::draw(spring_render, view);
			}
			else
			{

				UpdateMesh();

				givr::updateRenderable(face_geometry, cube_style, face_render);
				// render the mesh
				givr::style::draw(face_render, view);
			}
			givr::style::draw(mass_render, view);
		}

		bool FlagModel::isValid() const
		{
			return primatives::allValid(masses) && primatives::allValid(springs) && glm::isallfinite(g);
		}

		void FlagModel::SetupFaces()
		{
			faces.clear();

			// y faces
			for (size_t x = 0; x < FLAG_X - 1; x++)
			{
				for (size_t z = 0; z < FLAG_Y - 1; z++)
				{
					// positive and negative faces
					primatives::Face pface1;
					primatives::Face pface2;

					pface1.mass_a = &masses[x * FLAG_Y + z];
					pface1.mass_b = &masses[x * FLAG_Y + (z + 1)];
					pface1.mass_c = &masses[(x + 1) * FLAG_Y + (z + 1)];

					pface2.mass_a = &masses[(x + 1) * FLAG_Y + (z + 1)];
					pface2.mass_b = &masses[(x + 1) * FLAG_Y + z];
					pface2.mass_c = &masses[x * FLAG_Y + z];

					faces.push_back(pface1);
					faces.push_back(pface2);
				}
			}

			// update the faces areodynamic properties
			for (size_t i = 0; i < faces.size(); i++)
			{
				faces[i].cnd = FLAG_Cdn;
				faces[i].ctd = FLAG_Cdt;
				faces[i].rho = FLAG_rho;
			}
		}

		void FlagModel::UpdateMesh()
		{

			face_geometry.triangles().clear();

			for (size_t i = 0; i < faces.size(); i++)
			{
				face_geometry.push_back(
					givr::geometry::Triangle(
						givr::geometry::Point1(glm::vec3(faces[i].mass_a->p)),
						givr::geometry::Point2(glm::vec3(faces[i].mass_b->p)),
						givr::geometry::Point3(glm::vec3(faces[i].mass_c->p))));
			}
		}

		void FlagModel::setWireframe(bool _use_wireframe)
		{
			is_wireframe = _use_wireframe;
		}

		//////////////////////////////////////////////////
		////           Table Cloth Model             ////----------------------------------------------------------
		//////////////////////////////////////////////////

		TableClothModel::TableClothModel()
			: mass_geometry(givr::geometry::Radius(0.1f)),
			  mass_style(givr::style::Colour(1.f, 0.f, 0.f),
						 givr::style::LightPosition(100.f, 100.f, 100.f)),
			  spring_geometry(), spring_style(givr::style::Colour(0.f, 1.f, 0.f)),
			  face_geometry(),
			  cube_style(givr::style::Colour(1.0f, 0.0f, 1.0f), givr::style::LightPosition(100.f, 100.f, 100.f)),
				ground_geometry(),
			  ground_style(givr::style::Colour(0.3f, 0.3f, 0.3f), givr::style::LightPosition(100.f, 100.f, 100.f))
		{

			// setup the masses
			glm::vec3 offset = glm::vec3(-(float(TABLE_X) * TTILE_SIZE * 0.5), start_y, -(float(TABLE_Z) * TTILE_SIZE * 0.5));
			masses.resize(TABLE_X * TABLE_Z);
			for (size_t x = 0; x < TABLE_X; x++)
			{
				size_t base_index = x * TABLE_Z;
				for (size_t z = 0; z < TABLE_Z; z++)
				{
					float px = float(x) * TTILE_SIZE;
					float pz = float(z) * TTILE_SIZE;

					glm::vec3 p = glm::vec3(px, start_y, pz) + offset;
					masses[base_index + z].SetupMass(false, TTILE_MASS, p);
					masses[base_index + z].e = TABLE_e;
					masses[base_index + z].cf = TABLE_cf;
				}
			}

			SetupFaces();

			// setup the springs
			// calculate the scanning radius required to detect elements that are one element length in all axes away from the current
			float R = 2.4 * TTILE_SIZE;
			for (size_t i = 0; i < masses.size(); i++)
			{
				for (size_t j = i + 1; j < masses.size(); j++)
				{
					// calculate the distance between elements i and j
					float dist = glm::length(masses[i].p - masses[j].p);

					// if this is less than the scanning radius then add a spring
					if (dist < R)
					{
						primatives::Spring spring;
						spring.r = dist;
						spring.ks = TABLE_ks;
						spring.kd = TABLE_kd;
						spring.mass_a = &masses[i];
						spring.mass_b = &masses[j];
						spring.ka = TABLE_ka;
						springs.push_back(spring);
					}
				}
			}

			std::cout << "there are " << springs.size() << " springs\n";

			// setup the ground
			float x_dim = TABLE_EXTENT_X - TTILE_SIZE*1.5f;
			float y_dim = TABLE_EXTENT_Y - TTILE_SIZE*1.5f;
			ground_geometry.triangles().clear();
			ground_geometry.push_back(
				givr::geometry::Triangle(
					givr::geometry::Point1(glm::vec3(x_dim, -0.1f, y_dim)),
					givr::geometry::Point2(glm::vec3(x_dim, -0.1f, -y_dim)),
					givr::geometry::Point3(glm::vec3(-x_dim, -0.1f, y_dim))));

			ground_geometry.push_back(
				givr::geometry::Triangle(
					givr::geometry::Point1(glm::vec3(-x_dim, -0.1f, -y_dim)),
					givr::geometry::Point2(glm::vec3(x_dim, -0.1f, -y_dim)),
					givr::geometry::Point3(glm::vec3(-x_dim, -0.1f, y_dim))));

			// create renderable
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);

			ground_render = givr::createRenderable(ground_geometry, ground_style);
			face_render = givr::createRenderable(face_geometry, cube_style);
		}

		void TableClothModel::reset()
		{
			// As you add quantities to the primatives, they should be set here.
			//  set the initial positions to the correct positions
			// setup the masses
			glm::vec3 offset = glm::vec3(-(float(TABLE_X) * TTILE_SIZE * 0.5), start_y, -(float(TABLE_Z) * TTILE_SIZE * 0.5));
			masses.resize(TABLE_X * TABLE_Z);
			for (size_t x = 0; x < TABLE_X; x++)
			{
				size_t base_index = x * TABLE_Z;
				for (size_t z = 0; z < TABLE_Z; z++)
				{
					float px = float(x) * TTILE_SIZE;
					float pz = float(z) * TTILE_SIZE;

					glm::vec3 p = glm::vec3(px, start_y, pz) + offset;
					masses[base_index + z].SetupMass(false, TTILE_MASS, p);
					masses[base_index + z].e = TABLE_e;
					masses[base_index + z].cf = TABLE_cf;
				}
			}
			// The model should start non-vertical so we can see swaying action
		}

		void TableClothModel::step(float dt)
		{
			// loop through each spring and apply spring forces
			for (int i = 0; i < springs.size(); i++)
			{
				springs[i].ApplyForces();
			}

			// update the velocity and position of each mass
			for (int i = 0; i < masses.size(); i++)
			{
				masses[i].f += g * masses[i].mass;
				masses[i].Update(dt);
			}

			SolveCollision();
		}

		void TableClothModel::SolveCollision()
		{
			// loop through every mass and check for collision with the table

			// collision normal already known:
			glm::vec3 c_norm = glm::vec3(0.f, 1.f, 0.f);

			for (size_t i = 0; i < masses.size(); i++)
			{
				glm::vec3 temp = masses[i].p;
				float r = temp.x*temp.x + temp.z*temp.z;
				// collision detection if bellow the y=1.0 plane (prevents clipping problem)
				if ((temp.y <= 0.0f) && (masses[i].p_prev.y >= 0.0f) && (r < TABLE_R2))
				{
					// get the velocity magnitude normal to the collision
					float vnm = glm::dot(masses[i].v, c_norm);
					glm::vec3 vn = vnm * c_norm;
					// get the velocity tangent to the collision
					glm::vec3 vt = masses[i].v - vn;
					float vtm = glm::length(vt);

					// the new velocity in the normal direction
					vnm = -(masses[i].e) * vnm;
					vn = c_norm * vnm;

					// the new velocity magnitude in the tanget direction
					// this simulates friction
					vtm = 1.0f - ((masses[i].cf * vnm) / vtm);
					// if less than zero just set to zero
					// this ensures that an object can fully stop
					if (vtm < 0.f)
					{
						vtm = 0.f;
					}

					vt = vt * vtm;

					masses[i].v = vt + vn;
					masses[i].p.y = 0.f;
				}
			}
		}

		void TableClothModel::render(const ModelViewContext &view)
		{
			using namespace givr::geometry; // We use this alot in these functions

			// only create wireframe if wireframe is set to true
			if (is_wireframe)
			{
				// Add Mass render
				for (const primatives::Mass &mass : masses)
				{
					givr::addInstance(mass_render, glm::translate(mass.p));
				}

				// Clear and add springs
				spring_geometry.segments().clear();
				for (const primatives::Spring &spring : springs)
				{
					spring_geometry.push_back(
						Line(Point1(spring.mass_a->p), Point2(spring.mass_b->p)));
				}

				givr::updateRenderable(spring_geometry, spring_style, spring_render);

				// Render
				givr::style::draw(spring_render, view);
				givr::style::draw(mass_render, view);
			}
			else
			{

				UpdateMesh();

				givr::updateRenderable(face_geometry, cube_style, face_render);
				// render the mesh
				givr::style::draw(face_render, view);
				
			}

			//givr::style::draw(ground_render, view);
		}

		bool TableClothModel::isValid() const
		{
			return primatives::allValid(masses) && primatives::allValid(springs) && glm::isallfinite(g);
		}

		void TableClothModel::SetupFaces()
		{
			faces.clear();

			// y faces
			for (size_t x = 0; x < TABLE_X - 1; x++)
			{
				for (size_t z = 0; z < TABLE_Z - 1; z++)
				{
					// positive and negative faces
					primatives::Face pface1;
					primatives::Face pface2;

					pface1.mass_a = &masses[x * TABLE_Z + z];
					pface1.mass_b = &masses[x * TABLE_Z + (z + 1)];
					pface1.mass_c = &masses[(x + 1) * TABLE_Z + (z + 1)];

					pface2.mass_a = &masses[(x + 1) * TABLE_Z + (z + 1)];
					pface2.mass_b = &masses[(x + 1) * TABLE_Z + z];
					pface2.mass_c = &masses[x * TABLE_Z + z];

					faces.push_back(pface1);
					faces.push_back(pface2);
				}
			}
		}

		void TableClothModel::UpdateMesh()
		{
			face_geometry.triangles().clear();

			for (size_t i = 0; i < faces.size(); i++)
			{
				face_geometry.push_back(
					givr::geometry::Triangle(
						givr::geometry::Point1(glm::vec3(faces[i].mass_a->p)),
						givr::geometry::Point2(glm::vec3(faces[i].mass_b->p)),
						givr::geometry::Point3(glm::vec3(faces[i].mass_c->p))));
			}
		}

		void TableClothModel::setWireframe(bool _use_wireframe)
		{
			is_wireframe = _use_wireframe;
		}

		//////////////////////////////////////////////////
		////           InextensibleRopeModel            ////----------------------------------------------------------
		//////////////////////////////////////////////////

		InextensibleRopeModel::InextensibleRopeModel()
			: mass_geometry(givr::geometry::Radius(0.05f)),
			  mass_style(givr::style::Colour(1.f, 0.f, 0.f),
						 givr::style::LightPosition(100.f, 100.f, 100.f)),
			  spring_geometry(), spring_style(givr::style::Colour(0.5f, 0.f, 0.5f))
		{

			masses.resize(ROPE_NUM);

			for(size_t i = 0; i < masses.size(); i++)
			{
				glm::vec3 p = glm::vec3((ROPE_SPACING * float(i)), 0.0f, 0.0f);
				masses[i].SetupMass(false, ROPE_MASS, p);
			}

			// make the first mass fixed
			masses[0].fixed = true;
			// create renderable
			mass_render = givr::createInstancedRenderable(mass_geometry, mass_style);
			spring_render = givr::createRenderable(spring_geometry, spring_style);
		}

		void InextensibleRopeModel::reset()
		{
			// As you add quantities to the primatives, they should be set here.
			for (size_t i = 0; i < masses.size(); i++)
			{
				glm::vec3 p = glm::vec3((ROPE_SPACING * float(i)), 0.0f, 0.0f);
				masses[i].SetupMass(false, ROPE_MASS, p);
			}

			// make the first mass fixed
			masses[0].fixed = true;
		}

		void InextensibleRopeModel::step(float dt)
		{
			// sudo code:
			// first loop, compute initial positions based on velocity and gravity
			// then, compute corrections based using the FTL (follow the leader) algorithm
			// second, compute velocity using the method described in  Müller M, Kim TY, Chentanez N. Fast Simulation of Inextensible Hair and Fur. VRIPHYS.
			// 2012 May; 12 : 39 - 44

			// position update
			for(size_t i = 1; i < ROPE_NUM; i++)
			{
				primatives::Mass* mass = &masses[i];
				
				mass->p_prev = mass->p;
				
				// initial position guess
				mass->p = mass->p + mass->v * dt + (g - mass->v * ROPE_ka) * dt * dt;

				// FTL correction
				// the parent has already been updated due to the order of the loop
				glm::vec3 p_parent = masses[i-1].p;

				// project position to within the radius of the parent
				glm::vec3 disp = mass->p - p_parent;
				float dist = glm::length(disp);

				// apply the correction
				mass->correction = disp * ( (ROPE_SPACING / dist) - 1.0f);
				mass->p += mass->correction;
			}

			// velocity update
			for (size_t i = 1; i < ROPE_NUM - 1; i++)
			{
				primatives::Mass* mass = &masses[i];
				
				// the velocity update algorithm for DFTL
				mass->v = (mass->p - mass->p_prev - sd_value * masses[i+1].correction) / dt;
			}

			// update velocity for the last mass
			masses[ROPE_NUM-1].v = (masses[ROPE_NUM - 1].p - masses[ROPE_NUM - 1].p_prev) / dt;
		}

		void InextensibleRopeModel::render(const ModelViewContext &view)
		{
			using namespace givr::geometry; // We use this alot in these functions

			givr::addInstance(mass_render, glm::scale(glm::translate(glm::vec3(0.f)), glm::vec3(5.0f, 5.0f, 5.0f)) );
			if(is_wireframe)
			{
				for (const primatives::Mass &mass : masses)
				{
					givr::addInstance(mass_render, glm::translate(mass.p));
				}
			}


			
			// add springs
			spring_geometry.segments().clear();
			for(size_t i = 0; i < masses.size()-1; i++)
			{
				spring_geometry.push_back(
					Line(Point1(masses[i].p), Point2(masses[i+1].p)));
			}

			givr::updateRenderable(spring_geometry, spring_style, spring_render);

			// Render
			givr::style::draw(spring_render, view);
			
			givr::style::draw(mass_render, view);
		}

		bool InextensibleRopeModel::isValid() const
		{
			return primatives::allValid(masses) && glm::isallfinite(g);
		}

		void InextensibleRopeModel::setWireframe(bool _use_wireframe)
		{
			is_wireframe = _use_wireframe;
		}

	} // namespace models
} // namespace simulation

