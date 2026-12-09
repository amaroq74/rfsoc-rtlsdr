# Top-level convenience targets. See README.md.
PYNQ_REPO ?= $(HOME)/RFSoC-PYNQ
JOBS      ?= 8
BOARD     ?= xilinx@rfsoc4x2
BOARD_DIR ?= /home/xilinx/rfsoc-rtlsdr

HDL = hdl/rtlsdr_top.sv hdl/rtlsdr_regs.sv hdl/ring_writer.sv hdl/ddc_channel.sv \
      hdl/nco_mixer.sv hdl/poly_decim8.sv hdl/cic_decim.sv hdl/comp_fir_decim2.sv hdl/gain_requant.sv

.PHONY: all dsp lint sim shim test-sw bitstream deploy clean

all: dsp lint sim shim test-sw

dsp:            ## design filters, regenerate hdl/mem/*.mem, self-test model
	python3 dsp/design.py
	python3 dsp/model.py

lint:
	verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM -Wno-WIDTHEXPAND \
	    --top-module rtlsdr_top $(HDL)

sim:            ## bit-exact RTL vs model, 8 channels, incl. ring wrap-around
	python3 sim/run_top_sim.py --beats 200000
	python3 sim/run_top_sim.py --beats 200000 --ring-log2 12

shim:
	$(MAKE) -C sw/rtlsdr_shim

test-sw: shim   ## server (sim backend) + rtl_tcp client test + shim test
	python3 test/test_ddc_math.py
	cd sw/server && (python3 rtlsdr_server.py --backend sim & echo $$! > /tmp/rtlsdr_sim.pid); sleep 2; \
	  cd ../.. && python3 test/rtltcp_test.py 127.0.0.1; r1=$$?; \
	  $(MAKE) -C sw/rtlsdr_shim test; r2=$$?; \
	  kill `cat /tmp/rtlsdr_sim.pid`; exit $$((r1 || r2))

bitstream:      ## needs Vivado on PATH and an RFSoC-PYNQ checkout (PYNQ_REPO)
	vivado -mode batch -notrace -source vivado/build.tcl -tclargs $(PYNQ_REPO) $(JOBS)

deploy:         ## copy server + overlay to the board
	ssh $(BOARD) mkdir -p $(BOARD_DIR)
	scp sw/server/*.py vivado/out/rtlsdr.bit vivado/out/rtlsdr.hwh deploy/rtlsdr.service $(BOARD):$(BOARD_DIR)/

clean:
	rm -rf sim/build vivado/build vivado/out .Xil *.jou *.log
	$(MAKE) -C sw/rtlsdr_shim clean
