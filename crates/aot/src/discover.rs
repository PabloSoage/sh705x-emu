//! Recursive-descent SH-2E code discovery for SH7059 1.5 MB flash ROM.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use sh2e::decode::{DECODE, Op, sdisp12, simm8};
use sh7059::ROM_SIZE;

#[derive(Clone, Debug)]
pub struct DecodedInsn {
    pub pc: u32,
    pub code: u16,
    pub op: Op,
    pub slot: Option<(u16, Op)>,
}

#[derive(Clone, Debug)]
pub struct BasicBlock {
    pub start_pc: u32,
    pub insns: Vec<DecodedInsn>,
    pub succs: Vec<u32>,
    pub ends_with_call: bool,
}

#[derive(Clone, Debug)]
pub struct Region {
    pub id: usize,
    pub entry_pc: u32,
    pub blocks: Vec<BasicBlock>,
}

pub struct Discovery {
    pub blocks: BTreeMap<u32, BasicBlock>,
    pub regions: Vec<Region>,
    pub pc_to_region: BTreeMap<u32, usize>,
    /// The flash it was found in (see [`crate::abi::rom_hash`]).
    pub rom_hash: u64,
}

#[inline]
fn read_u16_rom(rom: &[u8], addr: u32) -> Option<u16> {
    let a = addr as usize;
    if (addr & 1) == 0 && a + 2 <= rom.len() {
        Some(u16::from_be_bytes([rom[a], rom[a + 1]]))
    } else {
        None
    }
}

#[inline]
fn read_u32_rom(rom: &[u8], addr: u32) -> Option<u32> {
    let a = addr as usize;
    if (addr & 3) == 0 && a + 4 <= rom.len() {
        Some(u32::from_be_bytes([
            rom[a],
            rom[a + 1],
            rom[a + 2],
            rom[a + 3],
        ]))
    } else {
        None
    }
}

#[inline]
fn is_rom_code(addr: u32) -> bool {
    (addr & 1) == 0 && (addr as usize) + 2 <= ROM_SIZE
}

#[inline]
fn has_delay_slot(op: Op) -> bool {
    matches!(
        op,
        Op::Bra
            | Op::Bsr
            | Op::Braf
            | Op::Bsrf
            | Op::Jmp
            | Op::Jsr
            | Op::Rts
            | Op::Rte
            | Op::Bts
            | Op::Bfs
    )
}

fn push_seed(visited: &mut BTreeSet<u32>, worklist: &mut VecDeque<u32>, pc: u32) {
    if is_rom_code(pc) && visited.insert(pc) {
        worklist.push_back(pc);
    }
}

fn discover_pass(
    rom: &[u8],
    visited_starts: &mut BTreeSet<u32>,
    worklist: &mut VecDeque<u32>,
    blocks: &mut BTreeMap<u32, BasicBlock>,
    covered_insns: &mut BTreeSet<u32>,
) {
    while let Some(start_pc) = worklist.pop_front() {
        if blocks.contains_key(&start_pc) {
            continue;
        }
        let mut insns = Vec::new();
        let mut pc = start_pc;
        let mut succs = Vec::new();
        let mut ends_with_call = false;

        for _ in 0..32 {
            let Some(code) = read_u16_rom(rom, pc) else {
                break;
            };
            let op = DECODE[code as usize];
            covered_insns.insert(pc);

            let slot = if has_delay_slot(op) {
                let slot_pc = pc.wrapping_add(2);
                let Some(sc) = read_u16_rom(rom, slot_pc) else {
                    break;
                };
                let sop = DECODE[sc as usize];
                if matches!(
                    op,
                    Op::Bra | Op::Bsr | Op::Braf | Op::Bsrf | Op::Jmp | Op::Jsr | Op::Rts | Op::Rte
                ) {
                    covered_insns.insert(slot_pc);
                }
                Some((sc, sop))
            } else {
                None
            };

            insns.push(DecodedInsn { pc, code, op, slot });

            let pc4 = pc.wrapping_add(4);
            let next2 = pc.wrapping_add(2);
            let mut term = false;
            match op {
                Op::Bra => {
                    let t = pc4.wrapping_add(sdisp12(code) << 1);
                    if is_rom_code(t) {
                        succs.push(t);
                    }
                    term = true;
                }
                Op::Bsr => {
                    let t = pc4.wrapping_add(sdisp12(code) << 1);
                    if is_rom_code(t) {
                        succs.push(t);
                    }
                    if is_rom_code(pc4) {
                        succs.push(pc4);
                    }
                    ends_with_call = true;
                    term = true;
                }
                Op::Braf | Op::Jmp | Op::Rts | Op::Rte => {
                    term = true;
                }
                Op::Bsrf | Op::Jsr => {
                    if is_rom_code(pc4) {
                        succs.push(pc4);
                    }
                    ends_with_call = true;
                    term = true;
                }
                Op::Bt | Op::Bf => {
                    let t = pc4.wrapping_add(simm8(code) << 1);
                    if is_rom_code(t) {
                        succs.push(t);
                    }
                    if is_rom_code(next2) {
                        succs.push(next2);
                    }
                    term = true;
                }
                Op::Bts | Op::Bfs => {
                    let t = pc4.wrapping_add(simm8(code) << 1);
                    if is_rom_code(t) {
                        succs.push(t);
                    }
                    if is_rom_code(next2) {
                        succs.push(next2);
                    }
                    term = true;
                }
                Op::Trapa | Op::Sleep | Op::Illegal => {
                    term = true;
                }
                _ => {}
            }

            if term {
                break;
            }
            pc = next2;
            if visited_starts.contains(&pc) {
                succs.push(pc);
                break;
            }
        }

        if insns.is_empty() {
            continue;
        }
        for &s in &succs {
            push_seed(visited_starts, worklist, s);
        }
        blocks.insert(
            start_pc,
            BasicBlock {
                start_pc,
                insns,
                succs,
                ends_with_call,
            },
        );
    }
}

/// Finds the code in `rom`: from the vectors (at 0 and at `vbr`), the direct branch
/// targets and code pointers in literal pools, and what a run of the firmware executed
/// (`covered`) and jumped to (`entered`). Every entered address starts a block of its own,
/// so a computed jump or a return from an interrupt lands on native code.
pub fn discover_firmware(rom: &[u8], vbr: u32, covered_pcs: &[u32], entered: &[u32]) -> Discovery {
    let mut visited_starts = BTreeSet::new();
    let mut worklist = VecDeque::new();
    let mut blocks = BTreeMap::new();
    let mut covered_insns = BTreeSet::new();

    // Reset vector + vector tables (0 and VBR)
    if let Some(reset_pc) = read_u32_rom(rom, 0) {
        push_seed(&mut visited_starts, &mut worklist, reset_pc);
    }
    if let Some(man_pc) = read_u32_rom(rom, 8) {
        push_seed(&mut visited_starts, &mut worklist, man_pc);
    }
    for vec_base in [0u32, vbr] {
        for v in 0..256u32 {
            if let Some(handler) = read_u32_rom(rom, vec_base.wrapping_add(v * 4)) {
                push_seed(&mut visited_starts, &mut worklist, handler);
            }
        }
    }

    // Linear scan over ROM for direct BRA (0xAxxx) / BSR (0xBxxx) targets
    // and MOV.L @(disp, PC) (0xDxxx) literal-pool code pointers
    for off in (0..rom.len()).step_by(2) {
        let code = u16::from_be_bytes([rom[off], rom[off + 1]]);
        let top = code >> 12;
        if top == 0xA || top == 0xB {
            let pc = off as u32;
            let t = pc.wrapping_add(4).wrapping_add(sdisp12(code) << 1);
            push_seed(&mut visited_starts, &mut worklist, t);
        } else if top == 0xD {
            let pc = off as u32;
            let lit = (pc.wrapping_add(4) & !3).wrapping_add(u32::from(code & 0xff) * 4);
            if let Some(target) = read_u32_rom(rom, lit)
                && (0x0000_0400..ROM_SIZE as u32).contains(&target)
            {
                push_seed(&mut visited_starts, &mut worklist, target);
            }
        }
    }

    discover_pass(
        rom,
        &mut visited_starts,
        &mut worklist,
        &mut blocks,
        &mut covered_insns,
    );

    // Seed any warmup-executed PC not already covered by a discovered block
    for &pc in covered_pcs {
        if !covered_insns.contains(&pc) {
            push_seed(&mut visited_starts, &mut worklist, pc);
        }
    }
    for &pc in entered {
        push_seed(&mut visited_starts, &mut worklist, pc);
    }
    discover_pass(
        rom,
        &mut visited_starts,
        &mut worklist,
        &mut blocks,
        &mut covered_insns,
    );

    // Group blocks into regions (up to 16 blocks per region)
    let mut assigned = BTreeSet::new();
    let mut regions = Vec::new();
    let mut pc_to_region = BTreeMap::new();
    let all_starts: Vec<u32> = blocks.keys().copied().collect();

    for seed in all_starts {
        if assigned.contains(&seed) {
            continue;
        }
        let reg_id = regions.len();
        let mut reg_blocks = Vec::new();
        let mut q = VecDeque::new();
        q.push_back(seed);
        assigned.insert(seed);

        while let Some(bpc) = q.pop_front() {
            let Some(blk) = blocks.get(&bpc) else {
                continue;
            };
            pc_to_region.insert(bpc, reg_id);
            reg_blocks.push(blk.clone());
            if !blk.ends_with_call && reg_blocks.len() + q.len() < 16 {
                for &s in &blk.succs {
                    if !assigned.contains(&s) && blocks.contains_key(&s) {
                        assigned.insert(s);
                        q.push_back(s);
                    }
                }
            }
        }

        if !reg_blocks.is_empty() {
            regions.push(Region {
                id: reg_id,
                entry_pc: seed,
                blocks: reg_blocks,
            });
        }
    }

    Discovery {
        blocks,
        regions,
        pc_to_region,
        rom_hash: crate::abi::rom_hash(rom),
    }
}
