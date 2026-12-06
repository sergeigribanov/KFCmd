#include "kfcmd/core/TrPh.hpp"

#include <iostream>

kfcmd::core::TrPh::TrPh(TTree *tree) : fChain(0), fCurrent(-1) {
  // if parameter tree is not specified (or zero), connect the file
  // used to generate this class and read the Tree.
  if (tree == 0) {
    TFile *f =
        (TFile *)gROOT->GetListOfFiles()->FindObject("tr_ph_run021171.root");
    if (!f || !f->IsOpen()) {
      f = new TFile("tr_ph_run021171.root");
    }
    if (f && !f->IsZombie()) {
      f->GetObject("tr_ph", tree);
    }
  }
  Init(tree);
}

kfcmd::core::TrPh::~TrPh() {
}

Int_t kfcmd::core::TrPh::GetEntry(Long64_t entry) {
  // Read contents of entry.
  if (!fChain) return 0;
  return fChain->GetEntry(entry);
}
Long64_t kfcmd::core::TrPh::LoadTree(Long64_t entry) {
  // Set the environment to read one entry
  if (!fChain) return -5;
  Long64_t centry = fChain->LoadTree(entry);
  if (centry < 0) return centry;
  if (fChain->GetTreeNumber() != fCurrent) {
    fCurrent = fChain->GetTreeNumber();
    Notify();
  }
  return centry;
}

void kfcmd::core::TrPh::Init(TTree *tree) {
  // The Init() function is called when the selector needs to initialize
  // a new tree or chain. Typically here the branch addresses and branch
  // pointers of the tree will be set.
  // It is normally not necessary to make changes to the generated
  // code, but the routine can be extended by the user if needed.
  // Init() will be called many times when running on PROOF
  // (once per file to be processed).

  // The list of the branches that could not be bound belongs to one tree: a
  // re-initialisation (PROOF opens one file after another) starts it afresh.
  missingBranches_.clear();

  // Set branch addresses and branch pointers
  if (!tree) return;
  fChain = tree;
  fCurrent = -1;
  fChain->SetMakeClass(1);

  // ---------------------------------------------------------------------------
  // Bind a branch ONLY IF the tree really has it.
  //
  // TTree::SetBranchAddress() reports an unknown branch on std::cerr and then
  // returns without touching the address it was given. The consequence used to
  // be that the variable kept whatever value the freshly created object had in
  // memory, which for the hand-made trees of the new CMD-3/CMD-4 simulations
  // (no "xbeam", "ybeam", "runnum", "evnum", ...) meant a fragment of the stack
  // - constant during a run, different between runs. See the long comment in
  // the header for the full story and for why zero is the correct default.
  //
  // Asking the tree first has a second, practical benefit: the file no longer
  // produces a screenful of "unknown branch" errors, and the names that were
  // not found are reported in a single line at the end of this method.
  // ---------------------------------------------------------------------------
  const auto bind = [this](const char* name, void* address, TBranch** branch) {
    // A defined value for every pointer: nothing is left uninitialised.
    *branch = nullptr;
    if (nullptr != fChain->GetBranch(name)) {
      fChain->SetBranchAddress(name, address, branch);
    } else {
      missingBranches_.push_back(name);
    }
  };

  bind("ebeam", &ebeam, &b_ebeam);
  bind("emeas", &emeas, &b_emeas);
  bind("demeas", &demeas, &b_demeas);
  bind("emeas0", &emeas0, &b_emeas0);
  bind("demeas0", &demeas0, &b_demeas0);
  bind("xbeam", &xbeam, &b_xbeam);
  bind("ybeam", &ybeam, &b_ybeam);
  bind("runnum", &runnum, &b_runnum);
  bind("finalstate_id", &finalstate_id, &b_finalstate_id);
  bind("evnum", &evnum, &b_evnum);
  bind("trigbits", &trigbits, &b_trigbits);
  bind("trigmchs", &trigmchs, &b_trigmchs);
  bind("trigtime", &trigtime, &b_trigtime);
  bind("time", &time, &b_time);
  bind("dcfittime", &dcfittime, &b_dcfittime);
  bind("anttime", &anttime, &b_anttime);
  bind("mutime", &mutime, &b_mutime);
  bind("is_coll", &is_coll, &b_is_coll);
  bind("is_bhabha", &is_bhabha, &b_is_bhabha);
  bind("nt_total", &nt_total, &b_nt_total);
  bind("ecaltot", &ecaltot, &b_ecaltot);
  bind("ecalneu", &ecalneu, &b_ecalneu);
  bind("z0", &z0, &b_z0);
  bind("nt", &nt, &b_nt);
  bind("it", it, &b_it);
  bind("tnhit", tnhit, &b_tnhit);
  bind("tlength", tlength, &b_tlength);
  bind("tphi", tphi, &b_tphi);
  bind("tth", tth, &b_tth);
  bind("tptot", tptot, &b_tptot);
  bind("tphiv", tphiv, &b_tphiv);
  bind("tthv", tthv, &b_tthv);
  bind("tptotv", tptotv, &b_tptotv);
  bind("trho", trho, &b_trho);
  bind("tdedx", tdedx, &b_tdedx);
  bind("tz", tz, &b_tz);
  bind("tt0", tt0, &b_tt0);
  bind("tant", tant, &b_tant);
  bind("tchi2r", tchi2r, &b_tchi2r);
  bind("tchi2z", tchi2z, &b_tchi2z);
  bind("tchi2ndf", tchi2ndf, &b_tchi2ndf);
  bind("tcharge", tcharge, &b_tcharge);
  bind("ten", ten, &b_ten);
  bind("tfc", tfc, &b_tfc);
  bind("tenlxe", tenlxe, &b_tenlxe);
  bind("tlengthlxe", tlengthlxe, &b_tlengthlxe);
  bind("tencsi", tencsi, &b_tencsi);
  bind("tenbgo", tenbgo, &b_tenbgo);
  bind("terr", terr, &b_terr);
  bind("terr0", terr0, &b_terr0);
  bind("txyzatlxe", txyzatlxe, &b_txyzatlxe);
  bind("tenconv", tenconv, &b_tenconv);
  bind("nph_total", &nph_total, &b_nph_total);
  bind("nph", &nph, &b_nph);
  bind("phen", phen, &b_phen);
  bind("phth", phth, &b_phth);
  bind("phphi", phphi, &b_phphi);
  bind("phrho", phrho, &b_phrho);
  bind("phrad", phrad, &b_phrad);
  bind("phen0", phen0, &b_phen0);
  bind("phth0", phth0, &b_phth0);
  bind("phphi0", phphi0, &b_phphi0);
  bind("pherr", pherr, &b_pherr);
  bind("phcsi", phcsi, &b_phcsi);
  bind("phbgo", phbgo, &b_phbgo);
  bind("phflag", phflag, &b_phflag);
  bind("phfc", phfc, &b_phfc);
  bind("nsim", &nsim, &b_nsim);
  bind("simtype", simtype, &b_simtype);
  bind("simorig", simorig, &b_simorig);
  bind("simmom", simmom, &b_simmom);
  bind("simphi", simphi, &b_simphi);
  bind("simtheta", simtheta, &b_simtheta);
  bind("simvtx", simvtx, &b_simvtx);
  bind("simvty", simvty, &b_simvty);
  bind("simvtz", simvtz, &b_simvtz);

  // One line for the whole set, printed once per tree. The corresponding
  // variables keep their zero value, so the fit stays deterministic; the
  // message only makes the truncation of the tree visible.
  if (!missingBranches_.empty()) {
    std::cerr << "[TrPh] the input tree does not contain "
              << missingBranches_.size()
              << " of the branches read by TrPh; their variables stay at zero:";
    for (const auto& name : missingBranches_) std::cerr << ' ' << name;
    std::cerr << std::endl;
  }

  Notify();
}

Bool_t kfcmd::core::TrPh::Notify() {
  // The Notify() function is called when a new file is opened. This
  // can be either for a new TTree in a TChain or when when a new TTree
  // is started when using PROOF. It is normally not necessary to make changes
  // to the generated code, but the routine can be extended by the
  // user if needed. The return value is currently not used.

  return kTRUE;
}

void kfcmd::core::TrPh::Show(Long64_t entry) {
  // Print contents of entry.
  // If entry is not specified, print current entry
  if (!fChain) return;
  fChain->Show(entry);
}
Int_t kfcmd::core::TrPh::Cut(Long64_t entry) {
  // This function may be called from Loop.
  // returns  1 if entry is accepted.
  // returns -1 otherwise.
  return 1;
}

bool kfcmd::core::TrPh::hasBranch(const char* name) const {
  if ((nullptr == fChain) || (nullptr == name)) return false;
  // TTree::GetBranch() returns null for a name the tree does not have; unlike
  // SetBranchAddress() it does not print anything, which is why it is used both
  // here and inside Init(). The lookup is a walk over the branch list, so a
  // caller inside a hot loop should cache the answer.
  return nullptr != fChain->GetBranch(name);
}

const std::vector<std::string>& kfcmd::core::TrPh::missingBranches() const {
  return missingBranches_;
}
