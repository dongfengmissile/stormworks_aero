//! What SWML keeps for mods: commands, typed options, translations, shared lists of content, and data that belongs to a world.
use crate::json::{self, Value};
use crate::{Error, Result, check, guarded, raw, read_text};
use alloc::string::{String, ToString};
use core::ffi::c_void;

fn parsed(text: Result<String>) -> Result<Value> { json::parse(&text?).map_err(|_| Error::INVALID) }

pub mod commands {
    //! Commands other mods and tools on this computer can run by name. Never sent over the network.
    use super::*;
    extern "C" fn run_one(e: *const raw::RawEvent, ctx: *mut c_void) {
        let f: fn(&str) = unsafe { core::mem::transmute(ctx) };
        let text = unsafe { crate::events::text((*e).data.cast()) };
        guarded(|| f(text));
    }
    /// Calls `f` with the arguments, on the game thread, when somebody runs "<this mod's id>.<name>".
    pub fn register(name: &str, help: &str, f: fn(&str)) -> Result {
        check(unsafe { raw::swml_rs_command(name.as_ptr(), name.len(), help.as_ptr(), help.len(), run_one, f as *mut c_void) })
    }
    /// Runs a command by its full name, a little later. Ok means it is waiting, not that it has worked.
    pub fn run(name: &str, arguments: &str) -> Result { check(unsafe { raw::swml_rs_command_run(name.as_ptr(), name.len(), arguments.as_ptr(), arguments.len()) }) }
}

pub mod options {
    //! Settings with a type, a range and a name for the player, as `settings.schema.json` beside mod.ini describes them.
    use super::*;
    pub fn get(id: &str) -> Result<Value> { parsed(read_text(|out, cap, needed| unsafe { raw::swml_rs_option(id.as_ptr(), id.len(), out, cap, needed) })) }
    /// Refused when the schema doesn't allow the value.
    pub fn set(id: &str, value: &Value) -> Result {
        let value = value.to_string();
        check(unsafe { raw::swml_rs_option_set(id.as_ptr(), id.len(), value.as_ptr(), value.len()) })
    }
}

pub mod translations {
    use super::*;
    /// `words`: an object with a text for every key.
    pub fn register(locale: &str, words: &Value) -> Result {
        let words = words.to_string();
        check(unsafe { raw::swml_rs_translations(locale.as_ptr(), locale.len(), words.as_ptr(), words.len()) })
    }
    /// The text for `key`, with `arguments` (an object) put in.
    pub fn translate(locale: &str, key: &str, arguments: &Value) -> Result<String> {
        let arguments = arguments.to_string();
        read_text(|out, cap, needed| unsafe { raw::swml_rs_translate(locale.as_ptr(), locale.len(), key.as_ptr(), key.len(), arguments.as_ptr(), arguments.len(), out, cap, needed) })
    }
}

pub mod content {
    //! Named lists several mods can add to, each entry checked against the list's schema.
    use super::*;
    /// A list of this mod's. Everybody, this mod too, uses it as "<this mod's id>.<list>".
    pub fn define(list: &str, version: u32, schema: &Value) -> Result {
        let schema = schema.to_string();
        check(unsafe { raw::swml_rs_content_define(list.as_ptr(), list.len(), version, schema.as_ptr(), schema.len()) })
    }
    pub fn put(list: &str, id: &str, value: &Value) -> Result {
        let value = value.to_string();
        check(unsafe { raw::swml_rs_content_put(list.as_ptr(), list.len(), id.as_ptr(), id.len(), value.as_ptr(), value.len()) })
    }
    pub fn get(list: &str, id: &str) -> Result<Value> {
        parsed(read_text(|out, cap, needed| unsafe { raw::swml_rs_content(list.as_ptr(), list.len(), id.as_ptr(), id.len(), out, cap, needed) }))
    }
    /// The names in a list, as an array.
    pub fn list(list: &str) -> Result<Value> { parsed(read_text(|out, cap, needed| unsafe { raw::swml_rs_content(list.as_ptr(), list.len(), core::ptr::null(), 0, out, cap, needed) })) }
}

pub mod world_data {
    //! Data of this mod that belongs to one world, up to 1 MB a name. SWML keeps it beside the world, not inside the game's save.
    use super::*;
    use alloc::vec::Vec;
    /// `version` is what it was written with. `recovered`: the newest copy was damaged, and this is the one before it.
    #[derive(Clone, Debug, PartialEq, Eq)]
    pub struct Kept { pub data: Vec<u8>, pub version: u32, pub recovered: bool }
    /// What is kept under `name` for the world that is loaded now. `Error::CONFLICT` when it was written with another version than
    /// `version`: read it with that one (or 0, for any) and write it anew.
    pub fn read(name: &str, version: u32) -> Result<Kept> {
        const RECOVERED: i32 = 3;
        let (mut stored, mut needed) = (0, 0);
        let mut code = unsafe { raw::swml_rs_world_read(name.as_ptr(), name.len(), version, &mut stored, core::ptr::null_mut(), 0, &mut needed) };
        if code != Error::BUFFER_SMALL.code() { check(code)?; }
        let mut data = alloc::vec![0u8; needed as usize];
        if !data.is_empty() { code = unsafe { raw::swml_rs_world_read(name.as_ptr(), name.len(), version, &mut stored, data.as_mut_ptr(), needed, &mut needed) }; }
        check(code)?;
        data.truncate(needed as usize);
        Ok(Kept { data, version: stored, recovered: code == RECOVERED })
    }
    pub fn write(name: &str, version: u32, data: &[u8]) -> Result { check(unsafe { raw::swml_rs_world_write(name.as_ptr(), name.len(), version, data.as_ptr(), data.len()) }) }
}
