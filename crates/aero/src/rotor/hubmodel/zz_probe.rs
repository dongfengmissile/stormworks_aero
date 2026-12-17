#[test]
fn probe_assets() {
    let mut k: Vec<_> = super::asset::library().iter().collect();
    k.sort_by(|a, b| a.0.cmp(b.0));
    for (name, p) in k {
        let (lo, hi) = p.mesh.bounds();
        let cols: std::collections::BTreeSet<_> = p.mesh.col.iter().map(|c| format!("{:02x}{:02x}{:02x}", c[0], c[1], c[2])).collect();
        println!("{name}: tris {} r {:.3} lo [{:.3},{:.3},{:.3}] hi [{:.3},{:.3},{:.3}] cols {:?} marks {:?}", p.mesh.tris(), p.mesh.radius(), lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], cols, p.marks.iter().map(|(n, v)| format!("{n}=[{:.3},{:.3},{:.3}]", v[0], v[1], v[2])).collect::<Vec<_>>());
    }
}
