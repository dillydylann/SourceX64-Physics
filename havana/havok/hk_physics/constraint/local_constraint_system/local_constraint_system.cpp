	#include <ivp_physics.hxx>
#include <ivp_template_constraint.hxx>

#include <hk_physics/physics.h>

#include <hk_physics/constraint/constraint.h>
#include <hk_physics/constraint/local_constraint_system/local_constraint_system.h>

#include <hk_physics/constraint/limited_ball_socket/limited_ball_socket_bp.h>
#include <hk_physics/constraint/limited_ball_socket/limited_ball_socket_constraint.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint.h>
#include <hk_physics/constraint/ragdoll/ragdoll_constraint_bp_builder.h>

hk_Local_Constraint_System::hk_Local_Constraint_System(hk_Environment* env, hk_Local_Constraint_System_BP* bp)
	: hk_Link_EF(env)
{
	m_n_iterations = bp->m_n_iterations + 2;
	m_size_of_all_vmq_storages = 0;
	m_minErrorTicks = bp->m_minErrorTicks;
	m_errorCount = 0;
	m_penetrationCount = 0;
	m_errorTolerance = bp->m_errorTolerance;
	m_is_active = false;
	m_needsSort = false;
	m_errorThisTick = 0.0f;
	m_client_data = NULL;
}

hk_Local_Constraint_System::~hk_Local_Constraint_System()
{
	for ( hk_Array<hk_Constraint *>::iterator i = m_constraints.start();
			m_constraints.is_valid(i);
			i = m_constraints.next( i ) )
	{
		hk_Constraint *constraint = m_constraints.get_element(i);
		constraint->constraint_system_deleted_event( this );
	}

	if ( m_is_active )
	{
		m_environment->get_controller_manager()->remove_controller_from_environment(this,IVP_TRUE); //silently
	}
}

void hk_Local_Constraint_System::get_constraints_in_system(hk_Array<hk_Constraint*>& constraints_out)
{
	for (hk_Array<hk_Constraint*>::iterator i = m_constraints.start();
		m_constraints.is_valid(i);
		i = m_constraints.next(i))
	{
		constraints_out.add_element(m_constraints.get_element(i));
	}
}

//@@CB
void hk_Local_Constraint_System::entity_deletion_event(hk_Entity* entity)
{
	m_bodies.search_and_remove_element(entity);

	if (!entity->get_core()->physical_unmoveable)
	{
		actuator_controlled_cores.remove(entity->get_core());
	}

	//	HK_BREAK;
}


//@@CB
void hk_Local_Constraint_System::core_is_going_to_be_deleted_event(IVP_Core* my_core)
{
	hk_Rigid_Body* rigid_body;

	if (m_bodies.length())
	{
		for (hk_Array<hk_Rigid_Body*>::iterator i = m_bodies.start();
			m_bodies.is_valid(i);
			i = m_bodies.next(i))
		{
			rigid_body = m_bodies.get_element(i);

			if (rigid_body->get_core() == my_core)
			{
				this->entity_deletion_event(rigid_body);
			}
		}
	}
}


void hk_Local_Constraint_System::constraint_deletion_event(hk_Constraint* constraint)
{
	m_constraints.search_and_remove_element_sorted(constraint);
	if (m_constraints.length())
	{
		recalc_storage_size();
	}
}


void hk_Local_Constraint_System::recalc_storage_size()
{
	m_size_of_all_vmq_storages = 0;
	for (hk_Array<hk_Constraint*>::iterator i = m_constraints.start();
		m_constraints.is_valid(i);
		i = m_constraints.next(i))
	{
		m_size_of_all_vmq_storages += m_constraints.get_element(i)->get_vmq_storage_size();
	}
}


void hk_Local_Constraint_System::add_constraint(hk_Constraint* constraint, int storage_size)
{
	bool isActive = m_is_active;
	if ( isActive )
	{
		deactivate();
	}
	m_constraints.add_element( constraint );
	
	int i = 1;
	do 
	{
		hk_Rigid_Body *b = constraint->get_rigid_body(i);
		if ( m_bodies.index_of( b ) <0)
		{
			m_bodies.add_element(b);
			if ( !b->get_core()->physical_unmoveable )
			{
				actuator_controlled_cores.add( b->get_core());
			}
		}
	} while (--i>=0);

	m_needsSort = true;

	if ( isActive )
	{
		activate();
	}
	m_size_of_all_vmq_storages += storage_size;	
}

void hk_Local_Constraint_System::activate()
{
	if (!m_is_active && m_bodies.length())
	{
		m_environment->get_controller_manager()->announce_controller_to_environment(this);
		m_is_active = true;
	}
}

void hk_Local_Constraint_System::deactivate()
{
	if (m_is_active && actuator_controlled_cores.len())
	{
		m_environment->get_controller_manager()->remove_controller_from_environment(this, IVP_FALSE);
		m_is_active = false;
	}
}

void hk_Local_Constraint_System::deactivate_silently()
{
	if (m_is_active && actuator_controlled_cores.len())
	{
		m_is_active = false;
		m_environment->get_controller_manager()->remove_controller_from_environment(this, IVP_TRUE);
	}
}

void hk_Local_Constraint_System::write_to_blueprint(hk_Local_Constraint_System_BP* bpOut)
{
	bpOut->m_damp = 1.0f;
	bpOut->m_tau = 1.0f;
	bpOut->m_n_iterations = m_n_iterations - 2;
	bpOut->m_minErrorTicks = m_minErrorTicks;
	bpOut->m_errorTolerance = m_errorTolerance;
	bpOut->m_active = m_is_active;
}

void hk_Local_Constraint_System::set_error_ticks(int error_ticks)
{
	m_minErrorTicks = error_ticks;
}

void hk_Local_Constraint_System::set_error_tolerance(float tolerance)
{
	m_errorTolerance = tolerance;
}

bool hk_Local_Constraint_System::has_error()
{
	return m_errorCount >= m_minErrorTicks;
}

void hk_Local_Constraint_System::clear_error()
{
	m_errorCount = 0;
}

void hk_Local_Constraint_System::report_square_error(float errSq)
{
	if ( errSq > m_errorThisTick )
	{
		m_errorThisTick = errSq;
	}
}

void hk_Local_Constraint_System::solve_penetration(IVP_Real_Object* pivp0, IVP_Real_Object* pivp1)
{
	if ( m_penetrationCount >= 4 )
		return;

	hk_Rigid_Body *b0 = static_cast<hk_Rigid_Body *>(pivp0);
	hk_Rigid_Body *b1 = static_cast<hk_Rigid_Body *>(pivp1);

	penetratepair_t &pair = m_penetrationPairs[m_penetrationCount];
	pair.obj0 = m_bodies.index_of( b0 );
	pair.obj1 = m_bodies.index_of( b1 );

	if ( pair.obj0 >= 0 && pair.obj1 >= 0 )
	{
		m_penetrationCount++;
	}
}

void hk_Local_Constraint_System::sort_constraints()
{
	hk_Array<hk_Constraint *> no_dof_constraints;

	for ( hk_Array<hk_Constraint *>::iterator i = m_constraints.start();
			m_constraints.is_valid(i);
			i = m_constraints.next( i ) )
	{
		hk_Constraint *constraint = m_constraints.get_element(i);
		if ( constraint->get_constraint_dof() == 0 )
		{
			no_dof_constraints.add_element( constraint );
		}
	}

	if ( !no_dof_constraints.length() )
		return;

	for ( hk_Array<hk_Constraint *>::iterator i = no_dof_constraints.start();
			no_dof_constraints.is_valid(i);
			i = no_dof_constraints.next( i ) )
	{
		m_constraints.search_and_remove_element( no_dof_constraints.get_element(i) );
	}

	for ( hk_Array<hk_Constraint *>::iterator i = no_dof_constraints.start();
			no_dof_constraints.is_valid(i);
			i = no_dof_constraints.next( i ) )
	{
		m_constraints.add_element( no_dof_constraints.get_element(i) );
	}
}

void hk_Local_Constraint_System::get_effected_entities(hk_Array<hk_Entity*>& ent_out)
{
	for (hk_Array<hk_Entity*>::iterator i = m_bodies.start();
		m_bodies.is_valid(i);
		i = m_bodies.next(i))
	{
		ent_out.add_element(m_bodies.get_element(i));
	}
}

//virtual hk_real get_minimum_simulation_frequency(hk_Array<hk_Entity> *);

static IVP_FLOAT GetMoveableMass( IVP_Core *pCore )
{
	if ( !pCore->physical_unmoveable && !pCore->pinned )
	{
		return pCore->get_mass();
	}

	return 0.0f;
}

void hk_Local_Constraint_System::apply_effector_PSI(hk_PSI_Info& pi, hk_Array<hk_Entity*>*)
{
	if ( m_needsSort )
	{
		sort_constraints();
		m_needsSort = false;
	}

	const int buffer_size = 150000;
	const int max_constraints = 1000;
	void *vmq_buffers[max_constraints + 1];
	alignas(16) char buffer[buffer_size];
	HK_ASSERT( m_size_of_all_vmq_storages < buffer_size );
	HK_ASSERT( m_constraints.length() <= max_constraints );

	m_errorThisTick = 0.0f;

	const hk_real taus[]  = { 1.0f, 1.0f, 0.8f, 0.6f, 0.4f, 0.4f, 0.4f, 0.4f, 0.4f, 0.0f };
	const hk_real damps[] = { 1.0f, 1.0f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.8f, 0.0f };

	// first do the setup
	{
		char *p_buffer = &buffer[0];
		for ( int i = 0; i < m_constraints.length(); i++ )
		{
			vmq_buffers[i] = (void *)p_buffer;
			int b_size = m_constraints.element_at(i)->setup_and_step_constraint( pi, (void *)p_buffer, 1.0f, 1.0f );
			p_buffer += b_size;
		}
	}

	// do the steps
	for ( int x = 0; x < m_n_iterations; x++ )
	{
		if ( taus[x] == 0.0f )
			break;

		for ( int i = m_constraints.length() - 1; i >= 0; i-- )
		{
			m_constraints.element_at(i)->step_constraint( pi, vmq_buffers[i], taus[x], damps[x] );
		}
		for ( int i = 0; i < m_constraints.length(); i++ )
		{
			m_constraints.element_at(i)->step_constraint( pi, vmq_buffers[i], taus[x], damps[x] );
		}
	}

	// push apart penetrating objects reported by solve_penetration()
	if ( m_penetrationCount )
	{
		IVP_FLOAT d_time = (IVP_FLOAT)m_environment->get_delta_PSI_time();
		IVP_DOUBLE speed_change = m_environment->get_gravity()->real_length() * ( 2.0 * d_time );

		IVP_FLOAT mass = 0.0f;
		for ( hk_Array<hk_Rigid_Body *>::iterator i = m_bodies.start();
				m_bodies.is_valid(i);
				i = m_bodies.next( i ) )
		{
			hk_Rigid_Body *body = m_bodies.get_element(i);
			if ( body )
			{
				mass += GetMoveableMass( body->get_core() );
			}
		}

		IVP_DOUBLE impulse = mass * speed_change;

		for ( int i = 0; i < m_penetrationCount; i++ )
		{
			IVP_Real_Object *obj0 = m_bodies.element_at( m_penetrationPairs[i].obj0 );
			IVP_Real_Object *obj1 = m_bodies.element_at( m_penetrationPairs[i].obj1 );

			IVP_Core *core0 = obj0->get_core();
			IVP_Core *core1 = obj1->get_core();

			const IVP_U_Point *pos0 = core0->get_position_PSI();
			const IVP_U_Point *pos1 = core1->get_position_PSI();

			IVP_U_Float_Point dir;
			dir.subtract( pos1, pos0 );
			IVP_FLOAT len = (IVP_FLOAT)dir.real_length_plus_normize();
			if ( len <= 0.01 )
			{
				// if the objects are exactly on top of each other just push along the X axis
				dir.set( 1.0f, 0.0f, 0.0f );
			}

			IVP_U_Float_Point push;
			push.set_multiple( &dir, impulse );

			if ( IVP_MTIS_SIMULATED( core1->movement_state ) && !core1->pinned )
			{
				obj1->async_push_object_ws( pos0, &push );
				IVP_U_Float_Point rot_speed( d_time, 0.0f, 0.0f );
				obj1->async_add_rot_speed_object_cs( &rot_speed );
			}

			if ( IVP_MTIS_SIMULATED( core0->movement_state ) && !core0->pinned )
			{
				push.mult( -1.0f );
				obj0->async_push_object_ws( pos0, &push );
				IVP_U_Float_Point rot_speed( -d_time, 0.0f, 0.0f );
				obj0->async_add_rot_speed_object_cs( &rot_speed );
			}
		}
		m_penetrationCount = 0;
	}

	if ( m_errorThisTick > m_errorTolerance * m_errorTolerance )
	{
		if ( m_errorCount <= m_minErrorTicks )
		{
			m_errorCount++;
		}
	}
	else
	{
		m_errorCount = 0;
	}
}

hk_real hk_Local_Constraint_System::get_epsilon()
{
	return 0.2f;
}
