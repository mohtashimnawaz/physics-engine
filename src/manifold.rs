use crate::collision::Contact;
use id_arena::Id;

#[derive(Debug, Clone)]
pub struct ContactManifold {
    pub a: Id<crate::body::RigidBody2D>,
    pub b: Id<crate::body::RigidBody2D>,
    pub contacts: Vec<Contact>,
}

impl ContactManifold {
    pub fn new(a: Id<crate::body::RigidBody2D>, b: Id<crate::body::RigidBody2D>) -> Self {
        Self { a, b, contacts: Vec::new() }
    }

    pub fn add(&mut self, c: Contact) {
        self.contacts.push(c);
    }
}
