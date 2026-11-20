pub(crate) fn order_storing_remove_all<T>(v: &mut Vec<T>, pred: impl Fn(&T) -> bool) {
    if !v.is_empty() {
        // Order-storing removal.
        let mut i = v.len() - 1;
        loop {
            if pred(&v[i]) {
                v.remove(i);
            }
            if i == 0 {
                break;
            } else {
                i -= 1;
            }
        }
    }
}
