//////////////////////////////////////////////////////////
// This class has been automatically generated on
// Tue Dec 24 21:50:46 2019 by ROOT version 6.18/04
// from TTree tr_ph/Tree with the non-collinear events
// found on file: tr_ph_run021171.root
//////////////////////////////////////////////////////////

#ifndef __KFCMD_TRPH_HPP__
#define __KFCMD_TRPH_HPP__

#include <TChain.h>
#include <TFile.h>
#include <TROOT.h>

#include <string>
#include <vector>

// Header file for the classes stored in the TTree if any.

namespace kfcmd {
  namespace core {
    class TrPh {
    public:
      TTree *fChain;   //! pointer to the analyzed TTree or TChain
      Int_t fCurrent;  //! current Tree number in a TChain

      // Fixed size dimensions of array or collections stored in the TTree if any.

      // =======================================================================
      // Declaration of leaf types.
      //
      // EVERY MEMBER BELOW IS ZERO-INITIALISED, AND THAT IS ESSENTIAL.
      //
      // The full CMD-3 reconstruction writes a "tr_ph" tree that contains all
      // the branches listed here. The hand-made trees of the new CMD-3 and
      // CMD-4 simulations, however, keep only a small subset of them, namely
      //
      //     nt, tpdg, tnhit, tcharge, tptot, tphi, trho, tth, tz, terr0
      //     and the "sim*" block
      //
      // and they contain neither "xbeam"/"ybeam" nor "runnum"/"evnum".
      //
      // Before these initialisers were added, TTree::SetBranchAddress() was
      // called for every name unconditionally. For a branch that the file does
      // not have it printed
      //
      //     Error in <TTree::SetBranchAddress>: unknown branch -> xbeam
      //
      // and then returned WITHOUT touching the address, so the variable kept
      // whatever happened to be in the freshly allocated object - for a float
      // typically a fragment of a pointer or of the stack left behind by
      // boost::program_options, TFile::Open() and similar machinery. Nothing
      // ever wrote into that variable again, therefore:
      //
      //   * its value was constant during one run of the program, and
      //   * the value changed from one start of the program to the next.
      //
      // Since "xbeam"/"ybeam" are used both as the beam position and as the
      // fixed x and y of the primary vertex "vtx0", the residual of a vertex
      // constraint became fl( fl(x_beam + s) - x_beam ) with an arbitrary
      // x_beam. For a large value the sum loses "s" completely and the
      // constraint is satisfied identically for every set of track parameters;
      // for a small value it behaves normally. That is exactly the observed
      // pattern "0 % converged in one run, 90 % in the next".
      //
      // With the initialisers below a missing branch leaves a DEFINED value:
      // zero. Zero is also the physically correct default for the new
      // simulations, where the beams sit on the detector axis.
      // =======================================================================
      Float_t ebeam = 0.f;
      Float_t emeas = 0.f;
      Float_t demeas = 0.f;
      Float_t emeas0 = 0.f;
      Float_t demeas0 = 0.f;
      Float_t xbeam = 0.f;
      Float_t ybeam = 0.f;
      Int_t runnum = 0;
      Int_t finalstate_id = 0;
      Int_t evnum = 0;
      Int_t trigbits = 0;
      Int_t trigmchs = 0;
      Float_t trigtime = 0.f;
      Float_t time = 0.f;
      Float_t dcfittime = 0.f;
      Float_t anttime = 0.f;
      Float_t mutime = 0.f;
      Int_t is_coll = 0;
      Int_t is_bhabha = 0;
      Int_t nt_total = 0;
      Float_t ecaltot = 0.f;
      Float_t ecalneu = 0.f;
      Float_t z0 = 0.f;
      Int_t nt = 0;
      Int_t it[2] = {0, 0};
      Int_t tnhit[20] = {0};                 //[nt]
      Float_t tlength[20] = {0.f};           //[nt]
      Float_t tphi[20] = {0.f};              //[nt]
      Float_t tth[20] = {0.f};               //[nt]
      Float_t tptot[20] = {0.f};             //[nt]
      Float_t tphiv[20] = {0.f};             //[nt]
      Float_t tthv[20] = {0.f};              //[nt]
      Float_t tptotv[20] = {0.f};            //[nt]
      Float_t trho[20] = {0.f};              //[nt]
      Float_t tdedx[20] = {0.f};             //[nt]
      Float_t tz[20] = {0.f};                //[nt]
      Float_t tt0[20] = {0.f};               //[nt]
      Float_t tant[20] = {0.f};              //[nt]
      Float_t tchi2r[20] = {0.f};            //[nt]
      Float_t tchi2z[20] = {0.f};            //[nt]
      Float_t tchi2ndf[20] = {0.f};          //[nt]
      Int_t tcharge[20] = {0};               //[nt]
      Float_t ten[20] = {0.f};               //[nt]
      Float_t tfc[20] = {0.f};               //[nt]
      Float_t tenlxe[20] = {0.f};            //[nt]
      Float_t tlengthlxe[20] = {0.f};        //[nt]
      Float_t tencsi[20] = {0.f};            //[nt]
      Float_t tenbgo[20] = {0.f};            //[nt]
      Float_t terr[20][3][3] = {};           //[nt]
      Float_t terr0[20][6][6] = {};          //[nt]
      Float_t txyzatlxe[20][3] = {};         //[nt]
      Int_t tenconv[20] = {0};               //[nt]
      Int_t nph_total = 0;
      Int_t nph = 0;
      Float_t phen[50] = {0.f};               //[nph]
      Float_t phth[50] = {0.f};               //[nph]
      Float_t phphi[50] = {0.f};              //[nph]
      Float_t phrho[50] = {0.f};              //[nph]
      Float_t phrad[50] = {0.f};              //[nph]
      Float_t phen0[50] = {0.f};              //[nph]
      Float_t phth0[50] = {0.f};              //[nph]
      Float_t phphi0[50] = {0.f};             //[nph]
      Float_t pherr[50][3] = {};              //[nph]
      Float_t phcsi[50] = {0.f};              //[nph]
      Float_t phbgo[50] = {0.f};              //[nph]
      Int_t phflag[50] = {0};                 //[nph]
      Int_t phfc[50] = {0};                   //[nph]
      Int_t nsim = 0;
      Int_t simtype[50] = {0};     //[nsim]
      Int_t simorig[50] = {0};     //[nsim]
      Float_t simmom[50] = {0.f};    //[nsim]
      Float_t simphi[50] = {0.f};    //[nsim]
      Float_t simtheta[50] = {0.f};  //[nsim]
      Float_t simvtx[50] = {0.f};    //[nsim]
      Float_t simvty[50] = {0.f};    //[nsim]
      Float_t simvtz[50] = {0.f};    //[nsim]

      // List of branches
      //
      // These pointers are outputs of TTree::SetBranchAddress(). They are
      // initialised to null for the same reason as the leaf variables above:
      // for a branch that the tree does not have they would otherwise keep an
      // arbitrary value. Nothing reads them, but a defined value makes the
      // object deterministic and lets a debugger show "no branch bound".
      TBranch *b_ebeam = nullptr;            //!
      TBranch *b_emeas = nullptr;            //!
      TBranch *b_demeas = nullptr;           //!
      TBranch *b_emeas0 = nullptr;           //!
      TBranch *b_demeas0 = nullptr;          //!
      TBranch *b_xbeam = nullptr;            //!
      TBranch *b_ybeam = nullptr;            //!
      TBranch *b_runnum = nullptr;           //!
      TBranch *b_finalstate_id = nullptr;    //!
      TBranch *b_evnum = nullptr;            //!
      TBranch *b_trigbits = nullptr;         //!
      TBranch *b_trigmchs = nullptr;         //!
      TBranch *b_trigtime = nullptr;         //!
      TBranch *b_time = nullptr;             //!
      TBranch *b_dcfittime = nullptr;        //!
      TBranch *b_anttime = nullptr;          //!
      TBranch *b_mutime = nullptr;           //!
      TBranch *b_is_coll = nullptr;          //!
      TBranch *b_is_bhabha = nullptr;        //!
      TBranch *b_nt_total = nullptr;         //!
      TBranch *b_ecaltot = nullptr;          //!
      TBranch *b_ecalneu = nullptr;          //!
      TBranch *b_z0 = nullptr;               //!
      TBranch *b_nt = nullptr;               //!
      TBranch *b_it = nullptr;               //!
      TBranch *b_tnhit = nullptr;            //!
      TBranch *b_tlength = nullptr;          //!
      TBranch *b_tphi = nullptr;             //!
      TBranch *b_tth = nullptr;              //!
      TBranch *b_tptot = nullptr;            //!
      TBranch *b_tphiv = nullptr;            //!
      TBranch *b_tthv = nullptr;             //!
      TBranch *b_tptotv = nullptr;           //!
      TBranch *b_trho = nullptr;             //!
      TBranch *b_tdedx = nullptr;            //!
      TBranch *b_tz = nullptr;               //!
      TBranch *b_tt0 = nullptr;              //!
      TBranch *b_tant = nullptr;             //!
      TBranch *b_tchi2r = nullptr;           //!
      TBranch *b_tchi2z = nullptr;           //!
      TBranch *b_tchi2ndf = nullptr;         //!
      TBranch *b_tcharge = nullptr;          //!
      TBranch *b_ten = nullptr;              //!
      TBranch *b_tfc = nullptr;              //!
      TBranch *b_tenlxe = nullptr;           //!
      TBranch *b_tlengthlxe = nullptr;       //!
      TBranch *b_tencsi = nullptr;           //!
      TBranch *b_tenbgo = nullptr;           //!
      TBranch *b_terr = nullptr;             //!
      TBranch *b_terr0 = nullptr;            //!
      TBranch *b_txyzatlxe = nullptr;        //!
      TBranch *b_tenconv = nullptr;          //!
      TBranch *b_nph_total = nullptr;        //!
      TBranch *b_nph = nullptr;              //!
      TBranch *b_phen = nullptr;             //!
      TBranch *b_phth = nullptr;             //!
      TBranch *b_phphi = nullptr;            //!
      TBranch *b_phrho = nullptr;            //!
      TBranch *b_phrad = nullptr;            //!
      TBranch *b_phen0 = nullptr;            //!
      TBranch *b_phth0 = nullptr;            //!
      TBranch *b_phphi0 = nullptr;           //!
      TBranch *b_pherr = nullptr;            //!
      TBranch *b_phcsi = nullptr;            //!
      TBranch *b_phbgo = nullptr;            //!
      TBranch *b_phflag = nullptr;           //!
      TBranch *b_phfc = nullptr;             //!
      TBranch *b_nsim = nullptr;             //!
      TBranch *b_simtype = nullptr;          //!
      TBranch *b_simorig = nullptr;          //!
      TBranch *b_simmom = nullptr;           //!
      TBranch *b_simphi = nullptr;           //!
      TBranch *b_simtheta = nullptr;         //!
      TBranch *b_simvtx = nullptr;           //!
      TBranch *b_simvty = nullptr;           //!
      TBranch *b_simvtz = nullptr;           //!

      TrPh(TTree *tree = 0);
      virtual ~TrPh();
      virtual Int_t Cut(Long64_t entry);
      virtual Int_t GetEntry(Long64_t entry);
      virtual Long64_t LoadTree(Long64_t entry);
      virtual void Init(TTree *tree);
      virtual void Loop(const std::string &, double magneticField) = 0;
      virtual Bool_t Notify();
      virtual void Show(Long64_t entry = -1);

      // =======================================================================
      // Queries for the "hand-made" trees of the new simulations.
      // =======================================================================
      //! Tell whether the bound tree really contains a branch with that name
      /*!
       * The answer is false before Init() has been given a tree, and false for
       * a null name. The method is cheap and may be called per event, although
       * a user program normally calls it once before its loop and caches the
       * result.
       *
       * A user program MUST consult this method before it relies on a quantity
       * that the new trees do not provide. The typical examples are "xbeam" and
       * "ybeam": the new simulations place the beams on the detector axis and
       * do not write these branches at all, so the corresponding members keep
       * the zero they were initialised with, and a value taken from them would
       * silently be zero rather than the real beam position.
       *
       * @param name (branch name, as used in TTree::SetBranchAddress)
       */
      bool hasBranch(const char* name) const;
      //! Names of the branches requested by Init() but absent from the tree
      /*!
       * The list is filled by Init() and is empty for a tree that contains
       * every branch the class reads. It is reported once on std::cerr at the
       * end of Init(), so a truncated tree cannot go unnoticed.
       */
      const std::vector<std::string>& missingBranches() const;

    private:
      //! Branches requested by Init() but not found in the bound tree
      std::vector<std::string> missingBranches_;
    };
  } // namespace core
}  // namespace kfcmd
#endif
