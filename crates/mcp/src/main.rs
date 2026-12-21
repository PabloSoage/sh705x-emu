//! `sh705x-mcp`: the MCP server over stdio. One JSON-RPC message per line in, one per
//! line out; logs go to stderr. Register it with an MCP client as a stdio server, e.g.
//! `claude mcp add sh705x -- sh705x-mcp`.

use std::io::{BufRead, Write};

fn main() {
    let mut server = mcp::Server::default();
    let stdin = std::io::stdin();
    let mut out = std::io::stdout().lock();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() {
            continue;
        }
        let answer = match serde_json::from_str::<serde_json::Value>(&line) {
            Ok(msg) => server.handle(&msg),
            Err(e) => Some(serde_json::json!({
                "jsonrpc": "2.0",
                "id": null,
                "error": { "code": -32700, "message": format!("parse error: {e}") },
            })),
        };
        if let Some(a) = answer
            && writeln!(out, "{a}").and_then(|_| out.flush()).is_err()
        {
            break;
        }
    }
}
