// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.

#include <ivp_physics.hxx>


#ifndef WIN32
#	 pragma implementation "ivp_phantom.hxx"
#endif
#include <ivp_phantom.hxx>

#include <ivp_mindist_intern.hxx>
#include <ivp_hull_manager.hxx>
#include <ivu_min_hash.hxx>

IVP_Template_Phantom::IVP_Template_Phantom(){
	P_MEM_CLEAR(this);
	exit_policy_extra_radius = 0.5f;
	exit_policy_extra_time = 0.5f;
}

void IVP_Controller_Phantom::add_listener_phantom( IVP_Listener_Phantom *listener){
	listeners.add(listener);
}

void IVP_Controller_Phantom::remove_listener_phantom( IVP_Listener_Phantom *listener){
	listeners.remove(listener);
}

void IVP_Controller_Phantom::fire_event_core_entered_volume(IVP_Core *core){
	for (int i = listeners.len()-1;i>=0;i--){
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->core_entered_volume(this,core);
	}
}

void IVP_Controller_Phantom::fire_event_core_left_volume(IVP_Core *core){
	for (int i = listeners.len()-1;i>=0;i--){
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->core_left_volume(this,core);
	}
}

void IVP_Controller_Phantom::add_sleeping_object(IVP_Real_Object *obj){
	obj->add_listener_object(this);
	set_of_sleeping_cores->add_element(obj->get_core());
}

void IVP_Controller_Phantom::remove_sleeping_object(IVP_Real_Object *obj){
	obj->remove_listener_object(this);
	set_of_sleeping_cores->remove_element(obj->get_core());
}

void IVP_Controller_Phantom::wake_all_sleeping_objects(){
	if (set_of_sleeping_cores){
		IVP_U_Set_Enumerator<IVP_Core> all_cores(set_of_sleeping_cores);
		IVP_Core *core;
		while ( (core = all_cores.get_next_element(set_of_sleeping_cores)) != NULL ){
			core->objects.element_at(0)->ensure_in_simulation();
		}
	}
	if (set_of_cores){
		IVP_U_Set_Enumerator<IVP_Core> all_cores(set_of_cores);
		IVP_Core *core;
		while ( (core = all_cores.get_next_element(set_of_cores)) != NULL ){
			core->objects.element_at(0)->ensure_in_simulation();
		}
	}
}

void IVP_Controller_Phantom::event_object_deleted( IVP_Event_Object *event){
	event_object_revived(event);
}

void IVP_Controller_Phantom::event_object_created( IVP_Event_Object *){
}

void IVP_Controller_Phantom::event_object_revived( IVP_Event_Object *event){
	// a sleeping core inside the phantom woke up (or got deleted)
	IVP_Core *core = event->real_object->get_core();
	if (!set_of_sleeping_cores->find_element(core)) return;

	remove_sleeping_object(event->real_object);

	if (set_of_cores && !mindist_core_counter->find_elem(core)){
		// core is not inside the phantom anymore
		fire_event_core_left_volume(core);
	}
}

void IVP_Controller_Phantom::event_object_frozen( IVP_Event_Object *){
}

IVP_Controller_Phantom::~IVP_Controller_Phantom(){
	if (set_of_cores){
		IVP_U_Set_Enumerator<IVP_Core> all_cores(set_of_cores);
		IVP_Core *core;
		while ( (core = all_cores.get_next_element(set_of_cores)) != NULL ){
			fire_event_core_left_volume(core);
		}
	}
	if (set_of_sleeping_cores){
		IVP_U_Set_Enumerator<IVP_Core> all_cores(set_of_sleeping_cores);
		IVP_Core *core;
		while ( (core = all_cores.get_next_element(set_of_sleeping_cores)) != NULL ){
			fire_event_core_left_volume(core);
		}
	}
	for (int i = listeners.len()-1;i>=0;i--){
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->phantom_is_going_to_be_deleted_event(this);
	}
	object->controller_phantom = 0;
	P_DELETE(mindist_core_counter);
	P_DELETE(mindist_object_counter);

	P_DELETE(set_of_objects);

	if (set_of_sleeping_cores){
		IVP_U_Set_Enumerator<IVP_Core> all_cores(set_of_sleeping_cores);
		IVP_Core *core;
		while ( (core = all_cores.get_next_element(set_of_sleeping_cores)) != NULL ){
			core->objects.element_at(0)->remove_listener_object(this);
		}
		P_DELETE(set_of_sleeping_cores);
	}
	P_DELETE(set_of_cores);
}

void IVP_Controller_Phantom::mindist_entered_volume(class IVP_Mindist *mindist)
{
	set_of_mindists.add_element(mindist);
	
	if (set_of_objects)
	{
		IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
        intp x = (intp)mindist_object_counter->find_elem( other_object );
		if (x)
		{
			mindist_object_counter->change_elem( other_object, (void *)(x+1));
		}
		else
		{
			mindist_object_counter->add_elem( other_object, (void *)1);
			set_of_objects->add_element(other_object);
		}
	}
	if (set_of_cores)
	{
		IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
		IVP_Core *other_core= other_object->get_core();
        intp x = (intp)mindist_core_counter->find_elem( other_core );
		if (x)
		{
			mindist_core_counter->change_elem( other_core, (void *)(x+1));
		}
		else
		{
			mindist_core_counter->add_elem( other_core, (void *)1);
			set_of_cores->add_element(other_core);
			if (set_of_sleeping_cores && set_of_sleeping_cores->find_element(other_core))
			{
				// core was sleeping inside the phantom and never left it, no event
				remove_sleeping_object(other_object);
			}
			else
			{
				fire_event_core_entered_volume(other_core);
			}
		}
	}
	
	
	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->mindist_entered_volume(this,mindist);
	}
}

void IVP_Controller_Phantom:: mindist_left_volume(class IVP_Mindist *mindist)
{
	set_of_mindists.remove_element(mindist);
	if (set_of_objects)
	{
        IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object){
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
        intp x = (intp)mindist_object_counter->find_elem( other_object );
		if (x>1)
		{
			mindist_object_counter->change_elem( other_object, (void *)(x-1));
		}
		else
		{
			mindist_object_counter->remove_elem( other_object);
			set_of_objects->remove_element(other_object);
		}
	}
	if (set_of_cores)
	{
        IVP_Real_Object *other_object;
		if (mindist->get_synapse(0)->get_object() == object)
		{
			other_object = mindist->get_synapse(1)->get_object();
		}
		else
		{
			other_object = mindist->get_synapse(0)->get_object();
		}
		IVP_Core *other_core= other_object->get_core();
        intp x = (intp)mindist_core_counter->find_elem( other_core );
		if (x>1)
		{
			mindist_core_counter->change_elem( other_core, (void *)(x-1));
		}
		else
		{
			mindist_core_counter->remove_elem( other_core);
			set_of_cores->remove_element(other_core);
			if (set_of_sleeping_cores && other_object->get_movement_state() == IVP_MT_NOT_SIM)
			{
				// mindist was removed because the core fell asleep, keep it until it wakes up
				add_sleeping_object(other_object);
			}
			else
			{
				fire_event_core_left_volume(other_core);
			}
		}
	}
	
	for (int i = listeners.len()-1;i>=0;i--)
	{
		IVP_Listener_Phantom *l = listeners.element_at(i);
		l->mindist_left_volume(this,mindist);
	}
}

IVP_Controller_Phantom::IVP_Controller_Phantom(IVP_Real_Object *object_in, const IVP_Template_Phantom *templat):
set_of_mindists(16)
{
	object = object_in;
	if (templat->manage_intruding_objects)
	{
		set_of_objects = new IVP_U_Set_Active<IVP_Real_Object>(16);
		mindist_object_counter = new IVP_VHash_Store(16);
	} 
	else 
	{
		set_of_objects = NULL;
		mindist_object_counter = NULL;
	}
	
	if (templat->manage_intruding_cores)
	{
		set_of_cores = new IVP_U_Set_Active<IVP_Core>(16);
		mindist_core_counter = new IVP_VHash_Store(16);
	} 
	else 
	{
		set_of_cores = NULL;
		mindist_core_counter = NULL;
	}

	if (templat->manage_intruding_cores && templat->manage_sleeping_cores)
	{
		set_of_sleeping_cores = new IVP_U_Set<IVP_Core>(16);
	}
	else
	{
		set_of_sleeping_cores = NULL;
	}

	
	if (templat->dont_check_for_unmoveables)
	{
		// don�t change anything here
		
	}
	else
	{
		if (object->get_movement_state() == IVP_MT_STATIC)
		{
			object->set_movement_state(IVP_MT_STATIC_PHANTOM);
			object->get_environment()->get_mindist_manager()->recheck_ov_element(object);
		}
	}
	
	exit_policy_extra_radius = templat->exit_policy_extra_radius;
	
	// loop through all invalid mindists and insert them into mindist set
	{
		IVP_Synapse_Real *syn;
		for (syn = object->invalid_synapses; syn; syn = syn->get_next())
		{
			IVP_Mindist *mindist = syn->get_mindist();
			mindist->mindist_function = IVP_MF_PHANTOM;
			
			mindist_entered_volume( mindist );
			mindist->is_in_phantom_set = IVP_TRUE;
		}
	}
	
	// loop through all exact mindists and mark them as phantom mindists
	{
		IVP_Synapse_Real *syn;
		for (syn = object->exact_synapses; syn; syn = syn->get_next())
		{
			IVP_Mindist *mindist = syn->get_mindist();
			mindist->mindist_function = IVP_MF_PHANTOM;
			
			if (mindist->get_length() < 0.0f)
			{
				mindist_entered_volume( mindist );
				mindist->is_in_phantom_set = IVP_TRUE;
			}
			else
			{
				mindist->is_in_phantom_set = IVP_FALSE;
			}
		}
	}
	
	// loop through all hull mindists and mark them as phantom mindists
	{
		IVP_Hull_Manager *hm = object->get_hull_manager();
		IVP_U_Min_List *ss = hm->get_sorted_synapses();
		
		IVP_U_Min_List_Enumerator mindists(ss);
		IVP_Listener_Hull *supers;
		while ( (supers = (IVP_Listener_Hull*)mindists.get_next_element()) != NULL )
		{
			if (supers->get_type() != IVP_HULL_ELEM_POLYGON) continue;
			IVP_Synapse_Real *syn = (IVP_Synapse_Real*)supers;
			
			
			IVP_Mindist *md = syn->get_mindist();
			if (md->mindist_function == IVP_MF_COLLISION)
			{
				md->mindist_function = IVP_MF_PHANTOM;
			}
		}
	}
	client_data = 0;
}


