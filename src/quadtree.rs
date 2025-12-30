use glam::Vec2;
use crate::shape::Aabb;
use id_arena::Id;

pub struct Quadtree<T> {
    bounds: Aabb,
    capacity: usize,
    items: Vec<(Id<T>, Aabb)>,
    children: Option<[Box<Quadtree<T>>; 4]>,
}

impl<T> Quadtree<T> {
    pub fn new(bounds: Aabb, capacity: usize) -> Self {
        Quadtree { bounds, capacity, items: Vec::new(), children: None }
    }

    pub fn insert(&mut self, id: Id<T>, aabb: Aabb) -> bool {
        if !self.bounds.intersects(&aabb) { return false; }
        if self.children.is_none() {
            if self.items.len() < self.capacity {
                self.items.push((id, aabb));
                return true;
            }
            self.subdivide();
        }
        if let Some(children) = &mut self.children {
            for c in children.iter_mut() {
                if c.insert(id, aabb.clone()) { return true; }
            }
        }
        // fallback
        self.items.push((id, aabb));
        true
    }

    fn subdivide(&mut self) {
        let mid = (self.bounds.min + self.bounds.max) * 0.5;
        let min = self.bounds.min;
        let max = self.bounds.max;
        let quads = [
            Aabb { min: min, max: mid },
            Aabb { min: Vec2::new(mid.x, min.y), max: Vec2::new(max.x, mid.y) },
            Aabb { min: Vec2::new(min.x, mid.y), max: Vec2::new(mid.x, max.y) },
            Aabb { min: mid, max: max },
        ];
        self.children = Some([
            Box::new(Quadtree::new(quads[0], self.capacity)),
            Box::new(Quadtree::new(quads[1], self.capacity)),
            Box::new(Quadtree::new(quads[2], self.capacity)),
            Box::new(Quadtree::new(quads[3], self.capacity)),
        ]);

        // reinsert existing
        let old = std::mem::take(&mut self.items);
        for (id, aabb) in old.into_iter() { self.insert(id, aabb); }
    }

    pub fn query(&self, range: &Aabb, out: &mut Vec<Id<T>>) {
        if !self.bounds.intersects(range) { return; }
        for (id, aabb) in &self.items {
            if aabb.intersects(range) { out.push(*id); }
        }
        if let Some(children) = &self.children {
            for c in children.iter() { c.query(range, out); }
        }
    }
}
