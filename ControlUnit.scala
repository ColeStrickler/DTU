package subsystem.rme
import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLBundleA
import freechips.rocketchip.regmapper._
import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.diplomacy.BufferParams.flow





case class ControlUnitRequestorPort(tlParams : TLBundleParameters) extends Bundle
{
    val ID = Output(UInt(tlParams.sourceBits.W))
}

case class ControlUnitTrapperPort(tlParams : TLBundleParameters, inMaxID: Int, params: RelMemParams) extends Bundle
{
    val baseReqSource = Output(UInt(log2Ceil(inMaxID).W))
    val ParentSrc = Output(UInt(log2Ceil(1 + params.nFetchUnits).W))
    val cacheLine = Output(UInt(512.W))
}

case class PackerAllocationRequest(inMaxID: Int, params: RelMemParams) extends Bundle {
    val baseID = UInt(log2Ceil(inMaxID).W)
    val ParentSrc = UInt(log2Ceil(1 + params.nFetchUnits).W)
    val first = Bool()
    val last = Bool()
    val expectedBytes = UInt(7.W)
}

// Reserve on the first accepted descriptor and finalize its count on the last.
// Allocation.ready must depend on available slots, not Allocation.valid.
class PackerAllocationGate(params: RelMemParams, inMaxID: Int, outMaxID: Int, config: Int) extends Module {
    val io = IO(new Bundle {
        val Request = Flipped(Decoupled(new RequestorFetchUnitPort(inMaxID, outMaxID, params)))
        val Out = Decoupled(new RequestorFetchUnitPort(inMaxID, outMaxID, params))
        val Allocation = Decoupled(new PackerAllocationRequest(inMaxID, params))
    })
    val first = io.Request.bits.descriptor.first
    val last = io.Request.bits.descriptor.last
    val canIssue = !(first || last) || io.Allocation.ready
    io.Out.bits := io.Request.bits
    io.Out.valid := io.Request.valid && canIssue
    io.Request.ready := io.Out.ready && canIssue
    io.Allocation.bits.baseID := io.Request.bits.descriptor.baseID
    io.Allocation.bits.ParentSrc := io.Request.bits.descriptor.ParentSrc
    io.Allocation.bits.first := first
    io.Allocation.bits.last := last
    io.Allocation.bits.expectedBytes := io.Request.bits.descriptor.expectedBytes
    io.Allocation.valid := io.Out.fire && (first || last)
    when (io.Request.valid) { assert(io.Request.bits.descriptor.config === config.U) }
    assert(io.Allocation.fire === (io.Request.fire && (first || last)))
}


// we only need the cached manager edge



/*
    Let's parameterize the width of this as well.

    We will have a single input into the control unit. We will output the active config #s along with the IDs

    We maybe can feed back the active config numbers to the Requestors such that they only output valid if that config is active 


    Let us actually reduce the size of the receiving fetch unit buffers. Lets place some asserts on them as well to reduce the size
*/

class ControlUnitRME(params: RelMemParams, tlOutEdge: TLEdgeOut, tlCachedEdge: TLEdgeIn, instance: Int)(
    implicit p: Parameters) extends Module {
    val tlParams = tlCachedEdge.bundle
    val outMaxID = (math.pow(2, tlOutEdge.bundle.sourceBits)-1).toInt
    val inMaxID = (math.pow(2, tlParams.sourceBits)-1).toInt
    val dataRegWidth = (1 << (params.maxDataSize + 1)) * 8
    val io = IO(new Bundle {
        val FetchUnitPort = Flipped(Decoupled(
            FetchUnitControlPort(tlParams, inMaxID, outMaxID, dataRegWidth, params = params)))
        // Two independent response-buffer queries for every config; queries never allocate.
        val PackerAdmission = Flipped(Vec(params.maxConfigs, Vec(2, new PackerAdmissionQuery(inMaxID, params))))
        val PackerAllocation = Flipped(Vec(params.maxConfigs,
            Decoupled(new PackerAllocationRequest(inMaxID, params))))
        val TrapperPort = Decoupled(ControlUnitTrapperPort(tlParams, inMaxID, params))
        val PackerRetired = Output(UInt(math.max(1, log2Ceil(params.maxConfigs)).W))
    }).suggestName(s"ctrlrio_$instance")

    val packerBanks = params.packerCounts.map { count =>
        Seq.fill(count)(Module(new PackerRME(params, inMaxID, outMaxID)))
    }
    val extractor = Module(new ColumnExtractor(params, inMaxID, outMaxID))
    val completed = Module(new RRArbiter(new PackerTrapperIO(inMaxID, params), params.packerCounts.sum))
    val inputConfig = io.FetchUnitPort.bits.reqTableEntry.descriptor.config
    val inputBaseID = io.FetchUnitPort.bits.reqTableEntry.descriptor.baseID
    val inputParentSrc = io.FetchUnitPort.bits.reqTableEntry.descriptor.ParentSrc
    val inputSlot = WireDefault(0.U(math.max(1, log2Ceil(params.packerCounts.sum)).W))
    val extractionSlot = RegEnable(inputSlot, io.FetchUnitPort.fire)
    io.FetchUnitPort.ready := false.B
    extractor.io.CtrlUnit.valid := false.B
    extractor.io.CtrlUnit.bits.data := io.FetchUnitPort.bits.data
    extractor.io.CtrlUnit.bits.position := io.FetchUnitPort.bits.reqTableEntry.descriptor.requestPlacement
    extractor.io.CtrlUnit.bits.extractionDescriptors := io.FetchUnitPort.bits.reqTableEntry.extractionDescriptors
    extractor.io.CtrlUnit.bits.extractionDescriptorsValid := io.FetchUnitPort.bits.reqTableEntry.extractionDescriptorsValid
    extractor.io.CtrlUnit.bits.descriptorIn := io.FetchUnitPort.bits.reqTableEntry.descriptor
    extractor.io.Packer.ready := false.B

    for (config <- 0 until params.maxConfigs) {
        val packers = packerBanks(config)
        val count = packers.size
        val active = RegInit(VecInit(Seq.fill(count)(false.B)))
        val baseIDs = Reg(Vec(count, UInt(log2Ceil(inMaxID).W)))
        val parentSources = Reg(Vec(count, UInt(log2Ceil(1 + params.nFetchUnits).W)))
        val free = VecInit(active.map(a => !a))
        def matches(baseID: UInt, parentSrc: UInt): Vec[Bool] =
            VecInit((0 until count).map(i =>
                active(i) && baseIDs(i) === baseID && parentSources(i) === parentSrc))
        def canAccept(baseID: UInt, parentSrc: UInt): Bool = {
            val hit = matches(baseID, parentSrc)
            val packerReady = VecInit(packers.map(_.io.ColExtractor.ready))
            extractor.io.CtrlUnit.ready && hit.asUInt.orR && packerReady(PriorityEncoder(hit))
        }
        val allocation = io.PackerAllocation(config)
        val allocationSlot = PriorityEncoder(free)
        val allocationHit = matches(allocation.bits.baseID, allocation.bits.ParentSrc)
        val updateSlot = Mux(allocation.bits.first, allocationSlot, PriorityEncoder(allocationHit))
        // An identity remains reserved through completion backpressure. A new
        // request with that identity must wait for the previous reply to retire.
        allocation.ready := Mux(allocation.bits.first,
            free.asUInt.orR && !allocationHit.asUInt.orR, allocationHit.asUInt.orR)
        when (allocation.fire) {
            assert(allocation.bits.ParentSrc <= params.maxConfigs.U)
            assert(allocation.bits.first || allocation.bits.last)
            when (!allocation.bits.first) { assert(PopCount(allocationHit) === 1.U) }
        }
        io.PackerAdmission(config).foreach(q => q.ready := canAccept(q.baseID, q.ParentSrc))

        val hit = matches(inputBaseID, inputParentSrc)
        val slot = PriorityEncoder(hit)
        val selected = inputConfig === config.U
        val accepted = selected && io.FetchUnitPort.fire
        when (selected) {
            io.FetchUnitPort.ready := canAccept(inputBaseID, inputParentSrc)
            extractor.io.CtrlUnit.valid := io.FetchUnitPort.valid && canAccept(inputBaseID, inputParentSrc)
            inputSlot := params.packerCounts.take(config).sum.U +& slot
        }
        when (accepted) {
            assert(PopCount(hit) === 1.U)
        }
        for ((packer, slotIndex) <- packers.zipWithIndex) {
            val globalSlot = params.packerCounts.take(config).sum + slotIndex
            when (allocation.fire && allocation.bits.first && allocationSlot === slotIndex.U) {
                active(slotIndex) := true.B
                baseIDs(slotIndex) := allocation.bits.baseID
                parentSources(slotIndex) := allocation.bits.ParentSrc
            }
            // A first-and-last descriptor targets the newly reserved slot directly.
            packer.io.ExpectedBytes.valid := allocation.fire && allocation.bits.last && updateSlot === slotIndex.U
            packer.io.ExpectedBytes.bits := allocation.bits.expectedBytes
            packer.io.ColExtractor.bits := extractor.io.Packer.bits
            packer.io.ColExtractor.valid := extractor.io.Packer.valid && extractionSlot === globalSlot.U
            when (extractionSlot === globalSlot.U) {
                extractor.io.Packer.ready := packer.io.ColExtractor.ready
            }
            completed.io.in(globalSlot) <> packer.io.Trapper
            when (packer.io.Trapper.fire) { active(slotIndex) := false.B }
            when (packer.io.ColExtractor.fire) {
                assert(active(slotIndex))
                assert(extractor.io.Packer.bits.descriptorIn.config === config.U)
                assert(baseIDs(slotIndex) === extractor.io.Packer.bits.descriptorIn.baseID)
                assert(parentSources(slotIndex) === extractor.io.Packer.bits.descriptorIn.ParentSrc)
            }
        }
    }
    when (io.FetchUnitPort.valid) { assert(inputConfig < params.maxConfigs.U) }
    io.TrapperPort.valid := completed.io.out.valid
    io.TrapperPort.bits.baseReqSource := completed.io.out.bits.BaseReqSrc
    io.TrapperPort.bits.ParentSrc := completed.io.out.bits.ParentSrc
    io.TrapperPort.bits.cacheLine := completed.io.out.bits.PackedLine
    completed.io.out.ready := io.TrapperPort.ready
    val packerConfigs = VecInit(params.packerCounts.zipWithIndex.flatMap { case (count, config) =>
        Seq.fill(count)(config.U(math.max(1, log2Ceil(params.maxConfigs)).W))
    })
    io.PackerRetired := packerConfigs(completed.io.chosen)
}
