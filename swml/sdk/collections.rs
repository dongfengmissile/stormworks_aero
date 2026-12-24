//! HashMap and HashSet, which `alloc` lacks. The order of the items isn't promised.
use alloc::vec::{self, Vec};
use core::borrow::Borrow;
use core::fmt;
use core::hash::{Hash, Hasher};
use core::iter::{FusedIterator, Map};
use core::ops::Index;
use core::slice;

struct Mix(u64);
impl Hasher for Mix {
    fn finish(&self) -> u64 { self.0 }
    fn write(&mut self, bytes: &[u8]) {
        for part in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..part.len()].copy_from_slice(part);
            self.write_u64(u64::from_le_bytes(word) ^ ((part.len() as u64) << 56));
        }
    }
    fn write_u8(&mut self, n: u8) { self.write_u64(n as u64) }
    fn write_u16(&mut self, n: u16) { self.write_u64(n as u64) }
    fn write_u32(&mut self, n: u32) { self.write_u64(n as u64) }
    fn write_u64(&mut self, n: u64) {
        let wide = (self.0 ^ n ^ 0x9e37_79b9_7f4a_7c15) as u128 * 0xd6e8_feb8_6659_fd93_u128;
        self.0 = wide as u64 ^ (wide >> 64) as u64;
    }
    fn write_usize(&mut self, n: usize) { self.write_u64(n as u64) }
}
fn hash<Q: Hash + ?Sized>(key: &Q) -> u64 {
    let mut h = Mix(0x2545_f491_4f6c_dd1d);
    key.hash(&mut h);
    h.finish()
}

#[derive(Clone)]
struct Item<K, V> { hash: u64, key: K, value: V }

/// The items in a row, and a table of where each one is: 0 for an empty place, else the item's number + 1.
#[derive(Clone)]
pub struct HashMap<K, V> { items: Vec<Item<K, V>>, table: Vec<u32> }

impl<K, V> HashMap<K, V> {
    pub const fn new() -> Self { HashMap { items: Vec::new(), table: Vec::new() } }
    pub fn len(&self) -> usize { self.items.len() }
    pub fn is_empty(&self) -> bool { self.items.is_empty() }
    pub fn clear(&mut self) {
        self.items.clear();
        self.table.fill(0);
    }
    pub fn iter(&self) -> Iter<'_, K, V> { Iter(self.items.iter().map(|i| (&i.key, &i.value))) }
    pub fn iter_mut(&mut self) -> IterMut<'_, K, V> { IterMut(self.items.iter_mut().map(|i| (&i.key, &mut i.value))) }
    pub fn keys(&self) -> impl ExactSizeIterator<Item = &K> { self.items.iter().map(|i| &i.key) }
    pub fn values(&self) -> impl ExactSizeIterator<Item = &V> { self.items.iter().map(|i| &i.value) }
    pub fn values_mut(&mut self) -> impl ExactSizeIterator<Item = &mut V> { self.items.iter_mut().map(|i| &mut i.value) }
    pub fn retain(&mut self, mut keep: impl FnMut(&K, &mut V) -> bool) {
        self.items.retain_mut(|i| keep(&i.key, &mut i.value));
        self.fill_table();
    }

    fn step(&self, place: usize) -> usize { (place + 1) & (self.table.len() - 1) }
    fn home(&self, hash: u64) -> usize { hash as usize & (self.table.len() - 1) }
    fn fill_table(&mut self) {
        self.table.fill(0);
        for n in 0..self.items.len() { self.put(n); }
    }
    /// Notes item `n` in the first empty place from its home on. There always is one.
    fn put(&mut self, n: usize) {
        let mut place = self.home(self.items[n].hash);
        while self.table[place] != 0 { place = self.step(place); }
        self.table[place] = n as u32 + 1;
    }
    fn push(&mut self, item: Item<K, V>) -> usize {
        let n = self.items.len();
        assert!(n < u32::MAX as usize - 1, "a HashMap this large isn't supported");
        self.items.push(item);
        if (n + 1) * 4 > self.table.len() * 3 {
            self.table = alloc::vec![0; (self.table.len() * 2).max(8)];
            self.fill_table();
        } else { self.put(n); }
        n
    }
    /// The place in the table that holds item `n`.
    fn place_of(&self, n: usize) -> usize {
        let mut place = self.home(self.items[n].hash);
        while self.table[place] != n as u32 + 1 { place = self.step(place); }
        place
    }
    fn take(&mut self, n: usize) -> Item<K, V> {
        let last = self.items.len() - 1;
        let mut hole = self.place_of(n);
        if n != last {
            let moved = self.place_of(last);
            self.table[moved] = n as u32 + 1;
        }
        let item = self.items.swap_remove(n);
        // Close the gap, so every item is still reached from its home without passing an empty place.
        let (mask, mut place) = (self.table.len() - 1, self.step(hole));
        while self.table[place] != 0 {
            let home = self.home(self.items[self.table[place] as usize - 1].hash);
            if place.wrapping_sub(home) & mask >= place.wrapping_sub(hole) & mask {
                self.table[hole] = self.table[place];
                hole = place;
            }
            place = self.step(place);
        }
        self.table[hole] = 0;
        item
    }
}

impl<K: Hash + Eq, V> HashMap<K, V> {
    pub fn with_capacity(n: usize) -> Self {
        let mut map = Self::new();
        map.items.reserve(n);
        if n > 0 { map.table = alloc::vec![0; (n * 4 / 3 + 1).next_power_of_two().max(8)]; }
        map
    }
    fn find<Q: Hash + Eq + ?Sized>(&self, key: &Q) -> Option<usize> where K: Borrow<Q> {
        if self.items.is_empty() { return None; }
        let hash = hash(key);
        let mut place = self.home(hash);
        loop {
            let n = (self.table[place] as usize).checked_sub(1)?;
            if self.items[n].hash == hash && self.items[n].key.borrow() == key { return Some(n); }
            place = self.step(place);
        }
    }
    pub fn get<Q: Hash + Eq + ?Sized>(&self, key: &Q) -> Option<&V> where K: Borrow<Q> { self.find(key).map(|n| &self.items[n].value) }
    pub fn get_mut<Q: Hash + Eq + ?Sized>(&mut self, key: &Q) -> Option<&mut V> where K: Borrow<Q> { self.find(key).map(|n| &mut self.items[n].value) }
    pub fn contains_key<Q: Hash + Eq + ?Sized>(&self, key: &Q) -> bool where K: Borrow<Q> { self.find(key).is_some() }
    /// The value that was there before. The old key stays.
    pub fn insert(&mut self, key: K, value: V) -> Option<V> {
        match self.find(&key) {
            Some(n) => Some(core::mem::replace(&mut self.items[n].value, value)),
            None => {
                self.push(Item { hash: hash(&key), key, value });
                None
            }
        }
    }
    pub fn remove<Q: Hash + Eq + ?Sized>(&mut self, key: &Q) -> Option<V> where K: Borrow<Q> { self.find(key).map(|n| self.take(n).value) }
    pub fn entry(&mut self, key: K) -> Entry<'_, K, V> {
        let at = self.find(&key);
        Entry { map: self, key, at }
    }
}

/// `map.entry(key).or_insert(value)`
pub struct Entry<'a, K, V> { map: &'a mut HashMap<K, V>, key: K, at: Option<usize> }
impl<'a, K: Hash + Eq, V> Entry<'a, K, V> {
    pub fn or_insert(self, value: V) -> &'a mut V { self.or_insert_with(|| value) }
    pub fn or_insert_with(self, make: impl FnOnce() -> V) -> &'a mut V {
        let n = match self.at {
            Some(n) => n,
            None => self.map.push(Item { hash: hash(&self.key), key: self.key, value: make() }),
        };
        &mut self.map.items[n].value
    }
    pub fn or_default(self) -> &'a mut V where V: Default { self.or_insert_with(V::default) }
    pub fn and_modify(self, change: impl FnOnce(&mut V)) -> Self {
        if let Some(n) = self.at { change(&mut self.map.items[n].value); }
        self
    }
}

type Pair<'a, K, V> = fn(&'a Item<K, V>) -> (&'a K, &'a V);
type PairMut<'a, K, V> = fn(&'a mut Item<K, V>) -> (&'a K, &'a mut V);
type Owned<K, V> = fn(Item<K, V>) -> (K, V);
pub struct Iter<'a, K, V>(Map<slice::Iter<'a, Item<K, V>>, Pair<'a, K, V>>);
pub struct IterMut<'a, K, V>(Map<slice::IterMut<'a, Item<K, V>>, PairMut<'a, K, V>>);
pub struct IntoIter<K, V>(Map<vec::IntoIter<Item<K, V>>, Owned<K, V>>);
macro_rules! iterator { ($([$($g:tt)*] $of:ty, $item:ty;)*) => { $(
    impl<$($g)*> Iterator for $of {
        type Item = $item;
        fn next(&mut self) -> Option<$item> { self.0.next() }
        fn size_hint(&self) -> (usize, Option<usize>) { self.0.size_hint() }
    }
    impl<$($g)*> ExactSizeIterator for $of {}
    impl<$($g)*> FusedIterator for $of {}
)* } }
iterator! { ['a, K, V] Iter<'a, K, V>, (&'a K, &'a V); ['a, K, V] IterMut<'a, K, V>, (&'a K, &'a mut V); [K, V] IntoIter<K, V>, (K, V); }
impl<'a, K, V> IntoIterator for &'a HashMap<K, V> { type Item = (&'a K, &'a V); type IntoIter = Iter<'a, K, V>; fn into_iter(self) -> Iter<'a, K, V> { self.iter() } }
impl<'a, K, V> IntoIterator for &'a mut HashMap<K, V> { type Item = (&'a K, &'a mut V); type IntoIter = IterMut<'a, K, V>; fn into_iter(self) -> IterMut<'a, K, V> { self.iter_mut() } }
impl<K, V> IntoIterator for HashMap<K, V> {
    type Item = (K, V);
    type IntoIter = IntoIter<K, V>;
    fn into_iter(self) -> IntoIter<K, V> { IntoIter(self.items.into_iter().map(|i| (i.key, i.value))) }
}
impl<K: Hash + Eq, V> Extend<(K, V)> for HashMap<K, V> { fn extend<I: IntoIterator<Item = (K, V)>>(&mut self, from: I) { for (k, v) in from { self.insert(k, v); } } }
impl<K: Hash + Eq, V> FromIterator<(K, V)> for HashMap<K, V> {
    fn from_iter<I: IntoIterator<Item = (K, V)>>(from: I) -> Self {
        let mut map = Self::new();
        map.extend(from);
        map
    }
}
impl<K: Hash + Eq, V, const N: usize> From<[(K, V); N]> for HashMap<K, V> { fn from(from: [(K, V); N]) -> Self { from.into_iter().collect() } }
impl<K, V> Default for HashMap<K, V> { fn default() -> Self { Self::new() } }
impl<K: fmt::Debug, V: fmt::Debug> fmt::Debug for HashMap<K, V> { fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result { f.debug_map().entries(self).finish() } }
impl<K: Hash + Eq, V: PartialEq> PartialEq for HashMap<K, V> { fn eq(&self, other: &Self) -> bool { self.len() == other.len() && self.iter().all(|(k, v)| other.get(k) == Some(v)) } }
impl<K: Hash + Eq, V: Eq> Eq for HashMap<K, V> {}
impl<K: Hash + Eq + Borrow<Q>, Q: Hash + Eq + ?Sized, V> Index<&Q> for HashMap<K, V> { type Output = V; fn index(&self, key: &Q) -> &V { self.get(key).expect("no such key in the HashMap") } }

#[derive(Clone)]
pub struct HashSet<T>(HashMap<T, ()>);
impl<T> HashSet<T> {
    pub const fn new() -> Self { HashSet(HashMap::new()) }
    pub fn len(&self) -> usize { self.0.len() }
    pub fn is_empty(&self) -> bool { self.0.is_empty() }
    pub fn clear(&mut self) { self.0.clear() }
    pub fn iter(&self) -> impl ExactSizeIterator<Item = &T> { self.0.keys() }
    pub fn retain(&mut self, mut keep: impl FnMut(&T) -> bool) { self.0.retain(|k, _| keep(k)) }
}
impl<T: Hash + Eq> HashSet<T> {
    /// False when it was already there.
    pub fn insert(&mut self, value: T) -> bool { self.0.insert(value, ()).is_none() }
    pub fn contains<Q: Hash + Eq + ?Sized>(&self, value: &Q) -> bool where T: Borrow<Q> { self.0.contains_key(value) }
    pub fn remove<Q: Hash + Eq + ?Sized>(&mut self, value: &Q) -> bool where T: Borrow<Q> { self.0.remove(value).is_some() }
}
impl<T> Default for HashSet<T> { fn default() -> Self { Self::new() } }
impl<T: Hash + Eq> Extend<T> for HashSet<T> { fn extend<I: IntoIterator<Item = T>>(&mut self, from: I) { for v in from { self.insert(v); } } }
impl<T: Hash + Eq> FromIterator<T> for HashSet<T> {
    fn from_iter<I: IntoIterator<Item = T>>(from: I) -> Self {
        let mut set = Self::new();
        set.extend(from);
        set
    }
}
impl<T: fmt::Debug> fmt::Debug for HashSet<T> { fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result { f.debug_set().entries(self.iter()).finish() } }
impl<T: Hash + Eq> PartialEq for HashSet<T> { fn eq(&self, other: &Self) -> bool { self.0 == other.0 } }
impl<T: Hash + Eq> Eq for HashSet<T> {}
