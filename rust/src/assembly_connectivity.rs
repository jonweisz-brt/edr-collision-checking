use std::collections::HashSet;

use crate::{Assembly, JointType};

#[derive(Clone, Debug, Default)]
pub struct AssemblyConnectivity {
    connected_links: Vec<Vec<usize>>,
}

impl AssemblyConnectivity {
    pub fn new(assembly: &Assembly, max_movable_joints: i32) -> Self {
        let mut connected_links = vec![Vec::new(); assembly.link_count()];
        for link_order_index in 0..assembly.link_count() {
            let link = assembly.get_link(link_order_index);
            let mut visited = HashSet::new();
            let mut connected_set = HashSet::new();
            let mut remaining_movable_joints = max_movable_joints;
            recurse_outward_adding_links(
                assembly,
                assembly.link_order[link.index() as usize],
                &mut connected_set,
                &mut visited,
                &mut remaining_movable_joints,
            );
            let mut connected = connected_set.into_iter().collect::<Vec<_>>();
            connected.sort_unstable();
            connected_links[link.index() as usize] = connected;
        }
        Self { connected_links }
    }

    pub fn get_connected_link_indices(&self, link_index: i32) -> &[usize] {
        if link_index < 0 {
            return &[];
        }
        self.connected_links
            .get(link_index as usize)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }
}

#[derive(Clone, Debug, Default)]
pub struct AssemblyConnectivityWithStrings {
    connected_link_names: std::collections::HashMap<String, Vec<String>>,
}

impl AssemblyConnectivityWithStrings {
    pub fn new(assembly: &Assembly, max_movable_joints: i32) -> Self {
        let connectivity = AssemblyConnectivity::new(assembly, max_movable_joints);
        let mut connected_link_names = std::collections::HashMap::new();
        for link_index in 0..assembly.link_count() {
            let link = assembly.get_link(link_index);
            let names = connectivity
                .get_connected_link_indices(link.index())
                .iter()
                .map(|&connected_index| assembly.get_link(connected_index).name().to_owned())
                .collect();
            connected_link_names.insert(link.name().to_owned(), names);
        }
        Self {
            connected_link_names,
        }
    }

    pub fn get_connected_link_names(&self, link_name: &str) -> &[String] {
        self.connected_link_names
            .get(link_name)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }
}

fn recurse_outward_adding_links(
    assembly: &Assembly,
    link_storage_index: usize,
    connected_links: &mut HashSet<usize>,
    visited: &mut HashSet<usize>,
    remaining_movable_joints: &mut i32,
) {
    let link = &assembly.links[link_storage_index];
    if !visited.insert(link.index() as usize) {
        return;
    }
    connected_links.insert(link.index() as usize);

    if let Some(parent_joint_index) = link.parent_joint_storage_index() {
        let parent_joint = &assembly.joints[parent_joint_index];
        let parent_link = &assembly.links[parent_joint.parent_link_storage_index()];
        if parent_joint.parameters().joint_type == JointType::Fixed {
            connected_links.insert(parent_link.index() as usize);
            recurse_outward_adding_links(
                assembly,
                parent_joint.parent_link_storage_index(),
                connected_links,
                visited,
                remaining_movable_joints,
            );
        } else if *remaining_movable_joints > 0 {
            *remaining_movable_joints -= 1;
            connected_links.insert(parent_link.index() as usize);
            recurse_outward_adding_links(
                assembly,
                parent_joint.parent_link_storage_index(),
                connected_links,
                visited,
                remaining_movable_joints,
            );
            *remaining_movable_joints += 1;
        }
    }

    for &child_joint_index in link.child_joint_storage_indices() {
        let child_joint = &assembly.joints[child_joint_index];
        let child_link = &assembly.links[child_joint.child_link_storage_index()];
        if child_joint.parameters().joint_type == JointType::Fixed {
            connected_links.insert(child_link.index() as usize);
            recurse_outward_adding_links(
                assembly,
                child_joint.child_link_storage_index(),
                connected_links,
                visited,
                remaining_movable_joints,
            );
        } else if *remaining_movable_joints > 0 {
            *remaining_movable_joints -= 1;
            connected_links.insert(child_link.index() as usize);
            recurse_outward_adding_links(
                assembly,
                child_joint.child_link_storage_index(),
                connected_links,
                visited,
                remaining_movable_joints,
            );
            *remaining_movable_joints += 1;
        }
    }
}
