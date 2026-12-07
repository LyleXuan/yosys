/*
 *  yosys -- Yosys Open SYnthesis Suite
 *
 *  Copyright (C) 2024  Yosys Contributors
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 *  hierarchy_timing
 *
 *  Estimate combinational arrival and required times across a kept hierarchy
 *  and store them where 'abc -use_timing_attrs' can see them.
 *
 *  Each combinational cell is one logic level. Registers restart arrival at
 *  0 and require their data input by the end of the period. A submodule
 *  instance adds the level count previously computed for that submodule
 *  (inputs assumed to arrive together; the latest input wins).
 *
 *  Attributes (picoseconds, one integer per wire bit):
 *    abc_arrival_ps      arrival time of this bit
 *    abc_required_ps     required time of this bit
 *    abc_min_required_ps module attribute: earliest required time among
 *                        sinks ABC will see as primary outputs (output ports,
 *                        register data pins, submodule input pins)
 *
 *  The default synthesis script does not call this pass.
 */

#include "kernel/yosys.h"
#include "kernel/sigtools.h"
#include "kernel/celltypes.h"
#include "kernel/utils.h"

#include <algorithm>
#include <limits>

USING_YOSYS_NAMESPACE
PRIVATE_NAMESPACE_BEGIN

static bool is_hier_ff(RTLIL::Cell *cell)
{
	if (cell->is_builtin_ff())
		return true;
	return cell->type.in(ID($ff), ID($dff), ID($dffe), ID($adff), ID($adffe),
			ID($aldff), ID($aldffe), ID($sdff), ID($sdffe), ID($sdffce),
			ID($dffsr), ID($dffsre), ID($dlatch), ID($adlatch), ID($dlatchsr));
}

// Depth of one combinational cell. Submodules and registers are handled
// by the caller. Unknown cells contribute 0 so they cannot invent slack.
static int combo_levels(IdString type)
{
	if (type.in(
			ID($not), ID($pos), ID($neg), ID($and), ID($or), ID($xor), ID($xnor),
			ID($reduce_and), ID($reduce_or), ID($reduce_xor), ID($reduce_xnor),
			ID($reduce_bool), ID($logic_not), ID($logic_and), ID($logic_or),
			ID($shl), ID($shr), ID($sshl), ID($sshr), ID($shift), ID($shiftx),
			ID($lt), ID($le), ID($eq), ID($ne), ID($eqx), ID($nex), ID($ge), ID($gt),
			ID($add), ID($sub), ID($mul), ID($div), ID($mod), ID($divfloor), ID($modfloor),
			ID($mux), ID($pmux), ID($bmux), ID($bwmux), ID($bweqx),
			ID($fa), ID($lcu), ID($alu), ID($macc),
			ID($_NOT_), ID($_AND_), ID($_NAND_), ID($_OR_), ID($_NOR_),
			ID($_XOR_), ID($_XNOR_), ID($_ANDNOT_), ID($_ORNOT_),
			ID($_MUX_), ID($_NMUX_), ID($_AOI3_), ID($_OAI3_), ID($_AOI4_), ID($_OAI4_),
			ID($_MUX4_), ID($_MUX8_), ID($_MUX16_)))
		return 1;
	return 0;
}

struct ModuleDepth {
	// Max level at each output-port bit with every input at level 0.
	dict<IdString, std::vector<int>> out_depth;
	int max_out = 0;
};

struct HierTimingWorker {
	RTLIL::Design *design;
	int period_ps;
	int ps_per_level;
	int period_levels;

	dict<IdString, ModuleDepth> depths;

	// Worst-case arrival level at each module input port (per bit).
	dict<IdString, dict<IdString, std::vector<int>>> in_arrival;
	// Tightest required level at each module output port (per bit).
	dict<IdString, dict<IdString, std::vector<int>>> out_required;
	// Per instance of a submodule: {max input arrival, min output required}.
	// Used to normalize a shared module so the worst input arrival and the
	// tightest output required, which may come from different instances, are
	// not stacked on top of each other.
	dict<IdString, std::vector<std::pair<int, int>>> inst_bounds;

	static int level_ps(int level, int ps_per_level)
	{
		if (level <= 0)
			return 0;
		long long ps = (long long)level * ps_per_level;
		if (ps > std::numeric_limits<int>::max())
			return std::numeric_limits<int>::max();
		return (int)ps;
	}

	RTLIL::Module *find_top() const
	{
		pool<IdString> instantiated;
		for (auto mod : design->modules())
			for (auto cell : mod->cells())
				if (design->module(cell->type))
					instantiated.insert(cell->type);
		RTLIL::Module *top = nullptr;
		for (auto mod : design->modules()) {
			if (instantiated.count(mod->name))
				continue;
			if (top)
				return nullptr;
			top = mod;
		}
		return top;
	}

	// One forward levelization with inputs at 0. Fills out_depth.
	void characterize(RTLIL::Module *mod)
	{
		ModuleDepth md;
		SigMap sigmap(mod);
		std::vector<RTLIL::Cell *> cells = mod->cells();
		int n = GetSize(cells);
		dict<RTLIL::Cell *, int> index;
		for (int i = 0; i < n; i++)
			index[cells[i]] = i;

		dict<SigBit, int> driver;
		std::vector<std::vector<int>> succ(n);
		std::vector<int> indeg(n, 0);

		for (int i = 0; i < n; i++) {
			RTLIL::Cell *cell = cells[i];
			for (auto &conn : cell->connections()) {
				if (!cell->output(conn.first))
					continue;
				for (auto bit : sigmap(conn.second))
					if (bit.wire)
						driver[bit] = i;
			}
		}
		for (int i = 0; i < n; i++) {
			RTLIL::Cell *cell = cells[i];
			pool<int> preds;
			for (auto &conn : cell->connections()) {
				if (!cell->input(conn.first))
					continue;
				for (auto bit : sigmap(conn.second)) {
					auto it = driver.find(bit);
					if (it != driver.end() && it->second != i)
						preds.insert(it->second);
				}
			}
			for (int p : preds) {
				succ[p].push_back(i);
				indeg[i]++;
			}
		}

		dict<SigBit, int> arrival;
		for (auto wire : mod->wires()) {
			if (!wire->port_input)
				continue;
			for (auto bit : sigmap(wire))
				if (bit.wire)
					arrival[bit] = 0;
		}

		std::vector<int> ready;
		for (int i = 0; i < n; i++)
			if (indeg[i] == 0)
				ready.push_back(i);
		std::vector<char> done(n, 0);
		size_t rp = 0;
		while (rp < ready.size()) {
			int i = ready[rp++];
			done[i] = 1;
			eval_cell(cells[i], sigmap, arrival, /*annotate_children=*/false);
			for (int s : succ[i]) {
				if (--indeg[s] == 0)
					ready.push_back(s);
			}
		}
		// Combinational loops: give remaining cells one pass.
		for (int i = 0; i < n; i++)
			if (!done[i])
				eval_cell(cells[i], sigmap, arrival, false);

		for (auto wire : mod->wires()) {
			if (!wire->port_output)
				continue;
			std::vector<int> dv(GetSize(wire), 0);
			for (int b = 0; b < GetSize(wire); b++) {
				SigBit bit = sigmap(SigBit(wire, b));
				int lv = 0;
				auto it = arrival.find(bit);
				if (it != arrival.end())
					lv = it->second;
				dv[b] = lv;
				md.max_out = std::max(md.max_out, lv);
			}
			md.out_depth[wire->name] = std::move(dv);
		}
		depths[mod->name] = std::move(md);
	}

	// Evaluate one cell. arrival is global levels (0 at registers and at
	// module inputs that have not been annotated yet).
	void eval_cell(RTLIL::Cell *cell, SigMap &sigmap,
			dict<SigBit, int> &arrival, bool annotate_children)
	{
		if (is_hier_ff(cell)) {
			for (auto &conn : cell->connections()) {
				if (!cell->output(conn.first))
					continue;
				for (auto bit : sigmap(conn.second))
					if (bit.wire)
						arrival[bit] = 0;
			}
			return;
		}

		int max_in = 0;
		bool any_in = false;
		for (auto &conn : cell->connections()) {
			if (!cell->input(conn.first))
				continue;
			for (auto bit : sigmap(conn.second)) {
				auto it = arrival.find(bit);
				if (it == arrival.end())
					continue;
				max_in = std::max(max_in, it->second);
				any_in = true;
			}
		}

		RTLIL::Module *sub = design->module(cell->type);
		if (sub) {
			auto dit = depths.find(sub->name);
			int fallback = dit != depths.end() ? dit->second.max_out : 0;
			if (annotate_children) {
				auto &child_in = in_arrival[sub->name];
				for (auto &conn : cell->connections()) {
					if (!cell->input(conn.first))
						continue;
					RTLIL::Wire *sw = sub->wire(conn.first);
					if (!sw)
						continue;
					auto lhs = sigmap(conn.second);
					auto &dest = child_in[conn.first];
					if ((int)dest.size() < GetSize(sw))
						dest.resize(GetSize(sw), 0);
					for (int i = 0; i < GetSize(lhs) && i < (int)dest.size(); i++) {
						int lv = 0;
						auto it = arrival.find(lhs[i]);
						if (it != arrival.end())
							lv = it->second;
						dest[i] = std::max(dest[i], lv);
					}
				}
			}
			for (auto &conn : cell->connections()) {
				if (!cell->output(conn.first))
					continue;
				const std::vector<int> *od = nullptr;
				if (dit != depths.end()) {
					auto oit = dit->second.out_depth.find(conn.first);
					if (oit != dit->second.out_depth.end())
						od = &oit->second;
				}
				auto bits = sigmap(conn.second);
				for (int i = 0; i < GetSize(bits); i++) {
					if (!bits[i].wire)
						continue;
					int depth = fallback;
					if (od && i < (int)od->size())
						depth = (*od)[i];
					int lv = (any_in ? max_in : 0) + depth;
					auto it = arrival.find(bits[i]);
					if (it == arrival.end() || it->second < lv)
						arrival[bits[i]] = lv;
				}
			}
			return;
		}

		int depth = combo_levels(cell->type);
		int lv = (any_in ? max_in : 0) + depth;
		for (auto &conn : cell->connections()) {
			if (!cell->output(conn.first))
				continue;
			for (auto bit : sigmap(conn.second)) {
				if (!bit.wire)
					continue;
				auto it = arrival.find(bit);
				if (it == arrival.end() || it->second < lv)
					arrival[bit] = lv;
			}
		}
	}

	void process_module(RTLIL::Module *mod, bool is_top)
	{
		// One module can be instantiated at several depths. Keep the slack of
		// the tightest instance, then re-base output required on the worst
		// input arrival of any instance.
		if (!is_top) {
			auto iit = inst_bounds.find(mod->name);
			if (iit != inst_bounds.end() && !iit->second.empty()) {
				int worst_in = 0;
				int min_slack = period_levels;
				for (auto &p : iit->second) {
					worst_in = std::max(worst_in, p.first);
					min_slack = std::min(min_slack, p.second - p.first);
				}
				if (min_slack < 0)
					min_slack = 0;
				int norm = std::min(period_levels, worst_in + min_slack);
				auto &oreq = out_required[mod->name];
				for (auto wire : mod->wires()) {
					if (!wire->port_output)
						continue;
					oreq[wire->name].assign(GetSize(wire), norm);
				}
			}
		}

		SigMap sigmap(mod);
		std::vector<RTLIL::Cell *> cells = mod->cells();
		int n = GetSize(cells);
		dict<SigBit, int> driver;
		std::vector<std::vector<int>> succ(n);
		std::vector<int> indeg(n, 0);

		for (int i = 0; i < n; i++) {
			for (auto &conn : cells[i]->connections()) {
				if (!cells[i]->output(conn.first))
					continue;
				for (auto bit : sigmap(conn.second))
					if (bit.wire)
						driver[bit] = i;
			}
		}
		for (int i = 0; i < n; i++) {
			pool<int> preds;
			for (auto &conn : cells[i]->connections()) {
				if (!cells[i]->input(conn.first))
					continue;
				for (auto bit : sigmap(conn.second)) {
					auto it = driver.find(bit);
					if (it != driver.end() && it->second != i)
						preds.insert(it->second);
				}
			}
			for (int p : preds) {
				succ[p].push_back(i);
				indeg[i]++;
			}
		}

		dict<SigBit, int> arrival;
		auto &ports_in = in_arrival[mod->name];
		for (auto wire : mod->wires()) {
			if (!wire->port_input)
				continue;
			auto it = ports_in.find(wire->name);
			for (int b = 0; b < GetSize(wire); b++) {
				SigBit bit = sigmap(SigBit(wire, b));
				if (!bit.wire)
					continue;
				int lv = 0;
				if (it != ports_in.end() && b < (int)it->second.size())
					lv = it->second[b];
				auto ait = arrival.find(bit);
				if (ait == arrival.end() || ait->second < lv)
					arrival[bit] = lv;
			}
		}

		std::vector<int> ready;
		for (int i = 0; i < n; i++)
			if (indeg[i] == 0)
				ready.push_back(i);
		std::vector<char> done(n, 0);
		std::vector<int> order;
		order.reserve(n);
		size_t rp = 0;
		while (rp < ready.size()) {
			int i = ready[rp++];
			done[i] = 1;
			order.push_back(i);
			eval_cell(cells[i], sigmap, arrival, true);
			for (int s : succ[i])
				if (--indeg[s] == 0)
					ready.push_back(s);
		}
		for (int i = 0; i < n; i++) {
			if (done[i])
				continue;
			order.push_back(i);
			eval_cell(cells[i], sigmap, arrival, true);
		}

		const int unconstrained = std::numeric_limits<int>::max() / 4;
		dict<SigBit, int> required;

		auto tighten = [&](SigBit bit, int req) {
			if (!bit.wire)
				return;
			if (req < 0)
				req = 0;
			auto it = required.find(bit);
			if (it == required.end() || it->second > req)
				required[bit] = req;
		};

		for (auto wire : mod->wires()) {
			if (!wire->port_output)
				continue;
			for (int b = 0; b < GetSize(wire); b++) {
				SigBit bit = sigmap(SigBit(wire, b));
				int req = period_levels;
				if (!is_top) {
					auto mit = out_required.find(mod->name);
					if (mit != out_required.end()) {
						auto pit = mit->second.find(wire->name);
						if (pit != mit->second.end() && b < (int)pit->second.size())
							req = pit->second[b];
					}
				}
				tighten(bit, req);
			}
		}

		for (auto cell : cells) {
			if (!is_hier_ff(cell))
				continue;
			for (auto &conn : cell->connections()) {
				if (!cell->input(conn.first) || conn.first == ID::CLK || conn.first == ID::C)
					continue;
				// Data-like pins. Clock stays unconstrained.
				if (conn.first.in(ID::CLR, ID::SET, ID::ARST, ID::SRST))
					continue;
				for (auto bit : sigmap(conn.second))
					tighten(bit, period_levels);
			}
		}

		for (int oi = GetSize(order) - 1; oi >= 0; oi--) {
			RTLIL::Cell *cell = cells[order[oi]];
			if (is_hier_ff(cell))
				continue;

			int min_out = unconstrained;
			bool any_out = false;
			for (auto &conn : cell->connections()) {
				if (!cell->output(conn.first))
					continue;
				for (auto bit : sigmap(conn.second)) {
					auto it = required.find(bit);
					if (it == required.end())
						continue;
					min_out = std::min(min_out, it->second);
					any_out = true;
				}
			}
			if (!any_out)
				min_out = period_levels;

			RTLIL::Module *sub = design->module(cell->type);
			if (sub) {
				auto dit = depths.find(sub->name);
				int fallback = dit != depths.end() ? dit->second.max_out : 0;
				int inst_in = 0;
				for (auto &conn : cell->connections()) {
					if (!cell->input(conn.first))
						continue;
					for (auto bit : sigmap(conn.second)) {
						auto it = arrival.find(bit);
						if (it != arrival.end())
							inst_in = std::max(inst_in, it->second);
					}
				}
				int inst_out = any_out ? min_out : period_levels;
				inst_bounds[sub->name].push_back({inst_in, inst_out});
				auto &child_req = out_required[sub->name];
				for (auto &conn : cell->connections()) {
					if (!cell->output(conn.first))
						continue;
					RTLIL::Wire *sw = sub->wire(conn.first);
					if (!sw)
						continue;
					auto bits = sigmap(conn.second);
					auto &dest = child_req[conn.first];
					if ((int)dest.size() < GetSize(sw))
						dest.resize(GetSize(sw), period_levels);
					const std::vector<int> *od = nullptr;
					if (dit != depths.end()) {
						auto oit = dit->second.out_depth.find(conn.first);
						if (oit != dit->second.out_depth.end())
							od = &oit->second;
					}
					for (int i = 0; i < GetSize(bits) && i < (int)dest.size(); i++) {
						int req = period_levels;
						auto it = required.find(bits[i]);
						if (it != required.end())
							req = it->second;
						dest[i] = std::min(dest[i], req);
						int depth = od && i < (int)od->size() ? (*od)[i] : fallback;
						// Input required is filled below from the tightest output.
						(void)depth;
					}
				}
				for (auto &conn : cell->connections()) {
					if (!cell->input(conn.first))
						continue;
					for (auto bit : sigmap(conn.second))
						tighten(bit, min_out - fallback);
				}
				continue;
			}

			int depth = combo_levels(cell->type);
			for (auto &conn : cell->connections()) {
				if (!cell->input(conn.first))
					continue;
				for (auto bit : sigmap(conn.second))
					tighten(bit, min_out - depth);
			}
		}

		// Write per-wire attributes. Also track the earliest required time
		// at sinks that become ABC primary outputs.
		int min_sink_ps = period_ps;
		bool any_sink = false;
		int max_arrival_level = 0;

		dict<RTLIL::Wire *, std::vector<int>> arr_attr, req_attr;
		auto touch = [&](RTLIL::Wire *w) {
			if (!arr_attr.count(w))
				arr_attr[w] = std::vector<int>(GetSize(w), 0);
			if (!req_attr.count(w))
				req_attr[w] = std::vector<int>(GetSize(w), period_ps);
		};

		for (auto &it : arrival) {
			SigBit bit = it.first;
			if (!bit.wire || bit.offset < 0 || bit.offset >= GetSize(bit.wire))
				continue;
			touch(bit.wire);
			int ps = level_ps(it.second, ps_per_level);
			arr_attr[bit.wire][bit.offset] = std::max(arr_attr[bit.wire][bit.offset], ps);
			max_arrival_level = std::max(max_arrival_level, it.second);
		}
		for (auto &it : required) {
			SigBit bit = it.first;
			if (!bit.wire || bit.offset < 0 || bit.offset >= GetSize(bit.wire))
				continue;
			touch(bit.wire);
			int ps = level_ps(it.second, ps_per_level);
			req_attr[bit.wire][bit.offset] = std::min(req_attr[bit.wire][bit.offset], ps);
		}

		for (auto &it : arr_attr) {
			bool nonzero = false;
			for (int v : it.second)
				if (v > 0)
					nonzero = true;
			if (nonzero)
				it.first->set_intvec_attribute(ID::abc_arrival_ps, it.second);
		}
		for (auto &it : req_attr) {
			bool tighter = false;
			for (int v : it.second)
				if (v > 0 && v < period_ps)
					tighter = true;
			if (tighter)
				it.first->set_intvec_attribute(ID::abc_required_ps, it.second);
		}

		auto consider_sink = [&](SigBit bit) {
			if (!bit.wire)
				return;
			auto it = required.find(bit);
			int lv = it == required.end() ? period_levels : it->second;
			int ps = level_ps(lv, ps_per_level);
			// A non-positive required time means the level estimate already
			// used the whole period. Ask ABC for about one level, not 1 ps,
			// so the delay target stays in the same unit as a real cell.
			if (ps <= 0)
				ps = ps_per_level;
			min_sink_ps = std::min(min_sink_ps, ps);
			any_sink = true;
		};
		for (auto wire : mod->wires())
			if (wire->port_output)
				for (auto bit : sigmap(wire))
					consider_sink(bit);
		for (auto cell : cells) {
			if (is_hier_ff(cell) || design->module(cell->type)) {
				for (auto &conn : cell->connections()) {
					if (!cell->input(conn.first))
						continue;
					if (conn.first.in(ID::CLK, ID::C, ID::CLR, ID::SET, ID::ARST, ID::SRST))
						continue;
					for (auto bit : sigmap(conn.second))
						consider_sink(bit);
				}
			}
		}
		if (any_sink && min_sink_ps < period_ps)
			mod->set_string_attribute(ID::abc_min_required_ps, std::to_string(min_sink_ps));

		if (max_arrival_level > 0 || (any_sink && min_sink_ps < period_ps))
			log("hierarchy_timing: %s max arrival %d levels (%d ps), earliest sink required %d ps\n",
					mod, max_arrival_level, level_ps(max_arrival_level, ps_per_level),
					any_sink ? min_sink_ps : period_ps);
	}

	void run(RTLIL::Module *top)
	{
		TopoSort<IdString> leaves_first;
		for (auto mod : design->modules()) {
			leaves_first.node(mod->name);
			for (auto cell : mod->cells())
				if (design->module(cell->type))
					leaves_first.edge(cell->type, mod->name);
		}
		leaves_first.sort();
		for (auto name : leaves_first.sorted) {
			RTLIL::Module *mod = design->module(name);
			if (mod)
				characterize(mod);
		}

		// Roots before the modules they instantiate.
		TopoSort<IdString> roots_first;
		for (auto mod : design->modules()) {
			roots_first.node(mod->name);
			for (auto cell : mod->cells())
				if (design->module(cell->type))
					roots_first.edge(mod->name, cell->type);
		}
		roots_first.sort();

		// Top-level inputs arrive at 0.
		for (auto wire : top->wires()) {
			if (!wire->port_input)
				continue;
			in_arrival[top->name][wire->name].assign(GetSize(wire), 0);
		}

		pool<IdString> reach;
		std::vector<IdString> stack;
		stack.push_back(top->name);
		while (!stack.empty()) {
			IdString name = stack.back();
			stack.pop_back();
			if (!reach.insert(name).second)
				continue;
			RTLIL::Module *mod = design->module(name);
			if (!mod)
				continue;
			for (auto cell : mod->cells())
				if (design->module(cell->type))
					stack.push_back(cell->type);
		}

		for (auto name : roots_first.sorted) {
			if (!reach.count(name))
				continue;
			RTLIL::Module *mod = design->module(name);
			if (mod)
				process_module(mod, mod == top);
		}
	}
};

struct HierarchyTimingPass : public Pass {
	HierarchyTimingPass() : Pass("hierarchy_timing",
			"propagate arrival/required times across module hierarchy for ABC") {}

	void help() override
	{
		//   |---v---|---v---|---v---|---v---|---v---|---v---|---v---|---v---|---v---|---v---|
		log("\n");
		log("    hierarchy_timing [options]\n");
		log("\n");
		log("Estimate combinational arrival and required times on a hierarchical\n");
		log("design and annotate them for 'abc -use_timing_attrs'. Each\n");
		log("combinational cell counts as one logic level. Registers restart\n");
		log("arrival at zero. Submodule instances add the level count of the\n");
		log("instantiated module. The default synthesis flow does not run this\n");
		log("pass.\n");
		log("\n");
		log("Written attributes:\n");
		log("\n");
		log("    abc_arrival_ps (wire, int vector)\n");
		log("        estimated arrival time of each bit, in picoseconds\n");
		log("\n");
		log("    abc_required_ps (wire, int vector)\n");
		log("        required time of each bit, when tighter than the period\n");
		log("\n");
		log("    abc_min_required_ps (module, string)\n");
		log("        earliest required time among sinks of this module\n");
		log("\n");
		log("    -top <module>\n");
		log("        design root. default: the unique module nobody instantiates\n");
		log("\n");
		log("    -period <ps>\n");
		log("        clock period in picoseconds (default: 1000)\n");
		log("\n");
		log("    -ps_per_level <ps>\n");
		log("        delay of one logic level, in picoseconds (default: 50).\n");
		log("        28nm standard-cell levels are often around 50-80 ps.\n");
		log("\n");
		log("Typical ASIC use, hierarchy kept, after techmap and before abc:\n");
		log("\n");
		log("    techmap\n");
		log("    hierarchy_timing -period 1538 -ps_per_level 60\n");
		log("    abc -liberty slow.lib -D 1538 -use_timing_attrs\n");
		log("\n");
	}

	void execute(std::vector<std::string> args, RTLIL::Design *design) override
	{
		log_header(design, "Executing HIERARCHY_TIMING pass.\n");

		std::string top_name;
		int period_ps = 1000;
		int ps_per_level = 50;

		size_t argidx;
		for (argidx = 1; argidx < args.size(); argidx++) {
			if (args[argidx] == "-top" && argidx + 1 < args.size()) {
				top_name = args[++argidx];
				continue;
			}
			if (args[argidx] == "-period" && argidx + 1 < args.size()) {
				period_ps = std::atoi(args[++argidx].c_str());
				continue;
			}
			if (args[argidx] == "-ps_per_level" && argidx + 1 < args.size()) {
				ps_per_level = std::atoi(args[++argidx].c_str());
				continue;
			}
			break;
		}
		extra_args(args, argidx, design);

		if (period_ps <= 0)
			log_cmd_error("Period must be positive.\n");
		if (ps_per_level <= 0)
			log_cmd_error("ps_per_level must be positive.\n");

		HierTimingWorker worker;
		worker.design = design;
		worker.period_ps = period_ps;
		worker.ps_per_level = ps_per_level;
		worker.period_levels = std::max(1, period_ps / ps_per_level);

		RTLIL::Module *top = nullptr;
		if (!top_name.empty()) {
			top = design->module(RTLIL::escape_id(top_name));
			if (!top)
				top = design->module(top_name);
		if (!top)
			log_cmd_error("Module '%s' not found.\n", top_name.c_str());
		} else {
			top = worker.find_top();
			if (!top) {
				log_warning("hierarchy_timing: cannot determine a unique top module; skipping.\n");
				return;
			}
		}

		log("hierarchy_timing: top %s, period %d ps, %d ps/level (%d levels of budget)\n",
				top, period_ps, ps_per_level, worker.period_levels);
		worker.run(top);
	}
} HierarchyTimingPass;

PRIVATE_NAMESPACE_END
