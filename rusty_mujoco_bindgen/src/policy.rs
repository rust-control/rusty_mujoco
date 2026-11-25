pub trait Policy {
    fn apply(self, mir: &mut crate::mir::Mir);
}
