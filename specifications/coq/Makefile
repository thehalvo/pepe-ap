# Makefile for FCC Redundant Channel Independence Proofs
#
# This Makefile compiles the Coq proof files for formal verification
# of FCC channel independence properties per CR-SYS-05 requirements.
#
# Prerequisites:
#   - Coq 8.13 or later (https://coq.inria.fr/)
#
# Usage:
#   make          - Compile all Coq files
#   make check    - Compile and check for admitted proofs
#   make clean    - Remove compiled files
#   make report   - Generate verification report

COQC = coqc
COQDEP = coqdep
COQFLAGS = -q

# Source files
VFILES = RedundantChannelIndependence.v

# Compiled files
VOFILES = $(VFILES:.v=.vo)
GLOBFILES = $(VFILES:.v=.glob)

.PHONY: all check clean report

all: $(VOFILES)

%.vo: %.v
	@echo "Compiling $<..."
	$(COQC) $(COQFLAGS) $<
	@echo "Successfully verified: $<"

check: all
	@echo ""
	@echo "=========================================="
	@echo "Checking for Admitted proofs..."
	@echo "=========================================="
	@for f in $(VFILES); do \
		echo ""; \
		echo "File: $$f"; \
		echo "--------------------"; \
		if grep -n "Admitted\." $$f; then \
			echo "WARNING: Contains admitted proofs"; \
		else \
			echo "OK: All proofs complete"; \
		fi; \
	done
	@echo ""
	@echo "=========================================="
	@echo "Theorem Summary"
	@echo "=========================================="
	@for f in $(VFILES); do \
		echo ""; \
		echo "File: $$f"; \
		echo "  Theorems: $$(grep -c "^Theorem" $$f)"; \
		echo "  Lemmas: $$(grep -c "^Lemma" $$f)"; \
		echo "  Admitted: $$(grep -c "Admitted\." $$f)"; \
	done

clean:
	rm -f $(VOFILES) $(GLOBFILES)
	rm -f *.vok *.vos .*.aux

report:
	@echo "=================================================================================="
	@echo "FCC REDUNDANT CHANNEL INDEPENDENCE VERIFICATION REPORT"
	@echo "=================================================================================="
	@echo ""
	@echo "Date: $$(date)"
	@echo ""
	@echo "Coq Version: $$($(COQC) --version | head -1)"
	@echo ""
	@echo "Source Files:"
	@for f in $(VFILES); do \
		echo "  - $$f ($$(wc -l < $$f) lines)"; \
	done
	@echo ""
	@echo "Theorem Index:"
	@echo "--------------"
	@for f in $(VFILES); do \
		echo ""; \
		echo "$$f:"; \
		grep -n "^Theorem\|^Lemma\|^Corollary" $$f | sed 's/^/  /'; \
	done
	@echo ""
	@echo "Proof Status:"
	@echo "-------------"
	@total_theorems=$$(grep -c "^Theorem\|^Lemma\|^Corollary" $(VFILES)); \
	admitted_proofs=$$(grep -c "Admitted\." $(VFILES)); \
	complete_proofs=$$((total_theorems - admitted_proofs)); \
	echo "  Total theorems/lemmas: $$total_theorems"; \
	echo "  Fully proven (QED): $$complete_proofs"; \
	echo "  Admitted: $$admitted_proofs"; \
	if [ $$admitted_proofs -eq 0 ]; then \
		echo ""; \
		echo "  STATUS: ALL PROOFS COMPLETE"; \
	else \
		echo ""; \
		echo "  STATUS: PARTIAL VERIFICATION"; \
		echo ""; \
		echo "Admitted proofs requiring manual verification:"; \
		grep -B5 "Admitted\." $(VFILES) | grep "^Theorem\|^Lemma" | sed 's/^/  - /'; \
	fi
	@echo ""
	@echo "Requirement Traceability:"
	@echo "-------------------------"
	@echo "  CR-SYS-05: fcc_common_cause_freedom, fcc_architecture_independence"
	@echo "  SR-FCC-01: fcc_data_isolation"
	@echo "  SR-AFDM-02: fcc_channels_non_interfering"
	@echo "  DR-FCC-05: fcc_fault_containment"
	@echo ""
	@echo "=================================================================================="
