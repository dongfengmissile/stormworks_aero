//! Reading and writing JSON: `json::parse(text)` gives a `Value`, and a `Value` prints as JSON (`value.to_string()`).
use alloc::{string::String, vec::Vec};
use core::fmt::{self, Write};

#[derive(Clone, Debug, PartialEq)]
pub enum Value { Null, Bool(bool), Number(f64), String(String), Array(Vec<Value>), Object(Vec<(String, Value)>) }

/// The byte where the text stops being JSON.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Error { pub at: usize }
impl fmt::Display for Error { fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result { write!(f, "not JSON at byte {}", self.at) } }

/// Nested deeper than this is refused, so a file can't use up the stack.
pub const MAX_DEPTH: usize = 64;

impl Value {
    /// The member of an object; the last one when the name is there twice.
    pub fn get(&self, name: &str) -> Option<&Value> { if let Value::Object(o) = self { o.iter().rev().find(|(k, _)| k == name).map(|(_, v)| v) } else { None } }
    pub fn at(&self, n: usize) -> Option<&Value> { self.as_array()?.get(n) }
    pub fn as_str(&self) -> Option<&str> { if let Value::String(s) = self { Some(s) } else { None } }
    pub fn as_f64(&self) -> Option<f64> { if let Value::Number(n) = self { Some(*n) } else { None } }
    pub fn as_bool(&self) -> Option<bool> { if let Value::Bool(b) = self { Some(*b) } else { None } }
    pub fn as_array(&self) -> Option<&[Value]> { if let Value::Array(a) = self { Some(a) } else { None } }
}
impl From<bool> for Value { fn from(v: bool) -> Self { Value::Bool(v) } }
impl From<f64> for Value { fn from(v: f64) -> Self { Value::Number(v) } }
impl From<i32> for Value { fn from(v: i32) -> Self { Value::Number(v as f64) } }
impl From<u32> for Value { fn from(v: u32) -> Self { Value::Number(v as f64) } }
impl From<&str> for Value { fn from(v: &str) -> Self { Value::String(String::from(v)) } }
impl From<String> for Value { fn from(v: String) -> Self { Value::String(v) } }
impl<T: Into<Value>> From<Vec<T>> for Value { fn from(v: Vec<T>) -> Self { Value::Array(v.into_iter().map(Into::into).collect()) } }
impl<const N: usize> From<[(&str, Value); N]> for Value { fn from(v: [(&str, Value); N]) -> Self { Value::Object(v.into_iter().map(|(k, v)| (String::from(k), v)).collect()) } }

fn quoted(s: &str, f: &mut fmt::Formatter) -> fmt::Result {
    f.write_char('"')?;
    for c in s.chars() {
        match c {
            '"' => f.write_str("\\\"")?,
            '\\' => f.write_str("\\\\")?,
            '\n' => f.write_str("\\n")?,
            c if c < ' ' => write!(f, "\\u{:04x}", c as u32)?,
            c => f.write_char(c)?,
        }
    }
    f.write_char('"')
}
impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Value::Null => f.write_str("null"),
            Value::Bool(b) => write!(f, "{b}"),
            Value::Number(n) if !n.is_finite() => f.write_str("null"),
            Value::Number(n) if *n != 0.0 && (n.abs() >= 1e16 || n.abs() < 1e-5) => write!(f, "{n:e}"),
            Value::Number(n) => write!(f, "{n}"),
            Value::String(s) => quoted(s, f),
            Value::Array(a) => {
                f.write_char('[')?;
                for (n, v) in a.iter().enumerate() {
                    if n > 0 { f.write_char(',')?; }
                    write!(f, "{v}")?;
                }
                f.write_char(']')
            }
            Value::Object(o) => {
                f.write_char('{')?;
                for (n, (k, v)) in o.iter().enumerate() {
                    if n > 0 { f.write_char(',')?; }
                    quoted(k, f)?;
                    write!(f, ":{v}")?;
                }
                f.write_char('}')
            }
        }
    }
}

pub fn parse(text: &str) -> Result<Value, Error> {
    let mut r = Reader { text, at: 0 };
    let v = r.value(0)?;
    r.blank();
    if r.at == text.len() { Ok(v) } else { r.no() }
}

struct Reader<'a> { text: &'a str, at: usize }
impl Reader<'_> {
    fn no<T>(&self) -> Result<T, Error> { Err(Error { at: self.at }) }
    fn peek(&self) -> u8 { self.text.as_bytes().get(self.at).copied().unwrap_or(0) }
    fn blank(&mut self) { while matches!(self.peek(), b' ' | b'\t' | b'\n' | b'\r') { self.at += 1; } }
    fn eat(&mut self, c: u8) -> bool {
        let there = self.peek() == c;
        if there { self.at += 1; }
        there
    }
    fn word(&mut self, word: &str, v: Value) -> Result<Value, Error> {
        if !self.text.as_bytes()[self.at..].starts_with(word.as_bytes()) { return self.no(); }
        self.at += word.len();
        Ok(v)
    }
    fn value(&mut self, depth: usize) -> Result<Value, Error> {
        self.blank();
        if depth > MAX_DEPTH { return self.no(); }
        match self.peek() {
            b'n' => self.word("null", Value::Null),
            b't' => self.word("true", Value::Bool(true)),
            b'f' => self.word("false", Value::Bool(false)),
            b'"' => Ok(Value::String(self.string()?)),
            b'[' => {
                let mut out = Vec::new();
                self.at += 1;
                self.blank();
                if self.eat(b']') { return Ok(Value::Array(out)); }
                loop {
                    out.push(self.value(depth + 1)?);
                    self.blank();
                    if self.eat(b']') { return Ok(Value::Array(out)); }
                    if !self.eat(b',') { return self.no(); }
                }
            }
            b'{' => {
                let mut out = Vec::new();
                self.at += 1;
                self.blank();
                if self.eat(b'}') { return Ok(Value::Object(out)); }
                loop {
                    self.blank();
                    let name = self.string()?;
                    self.blank();
                    if !self.eat(b':') { return self.no(); }
                    out.push((name, self.value(depth + 1)?));
                    self.blank();
                    if self.eat(b'}') { return Ok(Value::Object(out)); }
                    if !self.eat(b',') { return self.no(); }
                }
            }
            b'-' | b'0'..=b'9' => self.number(),
            _ => self.no(),
        }
    }
    fn digits(&mut self) -> Result<(), Error> {
        if !self.peek().is_ascii_digit() { return self.no(); }
        while self.peek().is_ascii_digit() { self.at += 1; }
        Ok(())
    }
    fn number(&mut self) -> Result<Value, Error> {
        let start = self.at;
        self.eat(b'-');
        if !self.eat(b'0') { self.digits()?; }
        if self.eat(b'.') { self.digits()?; }
        if self.eat(b'e') || self.eat(b'E') {
            if !self.eat(b'+') { self.eat(b'-'); }
            self.digits()?;
        }
        match self.text[start..self.at].parse::<f64>() { Ok(n) if n.is_finite() => Ok(Value::Number(n)), _ => self.no() }     // (1e999: too large)
    }
    fn hex(&mut self) -> Result<u32, Error> {
        let mut n = 0;
        for _ in 0..4 {
            let Some(d) = (self.peek() as char).to_digit(16) else { return self.no() };
            n = n * 16 + d;
            self.at += 1;
        }
        Ok(n)
    }
    fn string(&mut self) -> Result<String, Error> {
        if !self.eat(b'"') { return self.no(); }
        let mut out = String::new();
        loop {
            let start = self.at;
            while !matches!(self.peek(), b'"' | b'\\' | 0..=0x1f) { self.at += 1; }
            out.push_str(&self.text[start..self.at]);
            if self.eat(b'"') { return Ok(out); }
            if !self.eat(b'\\') { return self.no(); }
            let c = self.peek();
            self.at += 1;
            out.push(match c {
                b'"' | b'\\' | b'/' => c as char,
                b'b' => '\x08', b'f' => '\x0c', b'n' => '\n', b'r' => '\r', b't' => '\t',
                b'u' => {
                    let first = self.hex()?;
                    let code = match first {
                        0xd800..=0xdbff if self.eat(b'\\') && self.eat(b'u') => match self.hex()? {
                            second @ 0xdc00..=0xdfff => 0x10000 + ((first - 0xd800) << 10) + (second - 0xdc00),
                            _ => return self.no(),
                        },
                        _ => first,
                    };
                    // Half of a pair on its own is no character.
                    let Some(c) = char::from_u32(code) else { return self.no() };
                    c
                }
                _ => { self.at -= 1; return self.no() }
            });
        }
    }
}
