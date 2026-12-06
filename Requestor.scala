package subsystem.rme

import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLBundleA
import freechips.rocketchip.regmapper._
import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.diplomacy.BufferParams.flow
import _root_.subsystem.rme.IDAllocator
import scala.annotation.meta.param
import os.stat
import agu.AGUTop
import agu.AGUParams2
import agu.ShiftDivider
import midas.targetutils.SynthesizePrintf


case class ReqTicketInfo(reqIndexCount : Int, ticketWidth: Int) extends Bundle
{ 
  val index = UInt(log2Ceil(reqIndexCount).W)
  val ticket = UInt(ticketWidth.W)
  val valid = Bool()
}

object DESTINATION extends ChiselEnum {
  val CONTROL_UNIT, PREFETCH_UNIT, COMPOSITION = Value
}

case class RequestDescriptor(inMaxID:Int, outmaxID : Int, params: RelMemParams = RelMemParams()) extends Bundle
{
    val srcBits = log2Ceil(1 + params.nFetchUnits)
    val config = UInt(math.max(1, log2Ceil(params.maxConfigs)).W)
    val baseID = UInt(log2Ceil(inMaxID).W)
    val requestPlacement = UInt(7.W) // max of 64 places if we are doing 1 byte at a time selection
    val first = Bool() // first emitted descriptor for this parent request
    val last = Bool() // last emitted descriptor, including sparse composed requests
    val expectedBytes = UInt(7.W) // final packed byte count when last is true
    val done  = Bool()
    val dst = DESTINATION()
    // Downstream Requestor, used only for COMPOSITION. config remains local.
    val targetConfig = UInt(math.max(1, log2Ceil(params.maxConfigs)).W)
    val addr = UInt(log2Ceil((BigInt(1) << 47)).W)
    val size = UInt(3.W) // hardcode for max of 8 for now
    val ParentSrc = Output(UInt(srcBits.W))
  //  val ticket = UInt(16.W)
}


case class TrapperReq(params : TLBundleParameters, relmemParams : RelMemParams) extends Bundle
{
    val srcBits = log2Ceil(1 + relmemParams.nFetchUnits)
    val BaseRequest = Output(new TLBundleA(params))
    val configMatch = Output(UInt(log2Ceil(relmemParams.maxConfigs).W))
    val src = Output(UInt(srcBits.W))
    val isComposition = Output(Bool())
   // val ticket = Output(UInt(16.W))
}

// We want to change the entire thing to be wrapped in decoupledIO so that we can put in queue
case class RequestorTrapperPort(params : TLBundleParameters, relmemParams : RelMemParams) extends Bundle
{
   // val Request = DecoupledIO(Output(new TLBundleA(params))) // Send request to fetch unit 
    val trapperReq = DecoupledIO(TrapperReq(params, relmemParams))
}

case class ExtractionDescriptor(minDataSize: Int) extends Bundle {
    val start = UInt(log2Ceil(64).W)
    val pos = UInt(log2Ceil(64/minDataSize).W)
}


case class RequestorFetchUnitPort(inMaxID:Int, outmaxID : Int, params: RelMemParams = RelMemParams()) extends Bundle
{
    val descriptor = Output(new RequestDescriptor(inMaxID, outmaxID, params))
    val extractionDescriptor = Output(new ExtractionDescriptor(4))
}

case class RequestorAGUPort(bitwidth : Int = 32) extends Bundle
{
    //val doGen = Decoupled(Bool())
    val offsetAddrFromBase = Decoupled(UInt(bitwidth.W))    // input
    val offset = Flipped(Decoupled(UInt(bitwidth.W)))       // output
    val data_size = Output(UInt(8.W))                       // used by agu
    val extractionDescriptorsValid = Output(Vec(16, Bool()))
    val isComposed = Output(Bool())

}



class RequestorRME(params: RelMemParams, tlInEdge : TLEdge, tlOutEdge: TLEdge, tlOutBundle: TLBundle, config: Int)(
    implicit p: Parameters) extends Module{
        val tlOutParams = tlOutEdge.bundle
        //val tlOutBeats = tlOutEdge.numBeats(tlOutBundle.a.bits)
        val tlInParams = tlInEdge.bundle
        val outMaxID = (math.pow(2, tlOutParams.sourceBits)-1).toInt
        val inMaxID = (math.pow(2, tlInParams.sourceBits)-1).toInt
        val maxRMEOffsetBitWidth = log2Ceil(params.rmeAddressSize)


         def divideCeil(a: UInt, b: UInt): UInt = {
            (a + b - 1.U) / b
        }
        


        val io = IO(new Bundle {
            // Fetch Unit Port
            val FetchUnit = Decoupled(new RequestorFetchUnitPort(inMaxID, outMaxID, params))
            val first = Output(Bool())
            val DescriptorClientRequest = Decoupled(new DescriptorServerRequestState(params))
            val DescriptorServerResponse = Flipped(Decoupled(new DescriptorServerRequestResponse(params, 16)))




            //val done = Output(Bool())
            //val FetchReq = Decoupled(Output(new TLBundleA(tlInParams)))
            //val isBaseRequest = Output(Bool())

            // Control Unit Port
            //val ControlUnit = Flipped(Valid(ControlUnitRequestorPort(tlInParams)))

            // Config Port
            val Config = Flipped(RMEConfigPortIO(params))

            // Trapper Port
            val Trapper = Flipped(RequestorTrapperPort(tlInParams, params))

            val agu = new RequestorAGUPort(maxRMEOffsetBitWidth)

        }).suggestName(s"requestorio_$config")

        val CacheLineSize = 64 // cache line size in bytes

        // this isn't entirely flexible, assumes 1 bit source expansion

        val base_allowed_id = math.pow(2, tlOutParams.sourceBits-1).toInt
        val total_ids = outMaxID - base_allowed_id
        val start_id = base_allowed_id + (total_ids/params.maxConfigs)*config
        val num_config_alloc_id = (total_ids/params.maxConfigs) -1
        //val id_allocator = Module(new IDAllocator(start_id, start_id + num_config_alloc_id))
        
    

        /*
            We operate on a single bit state machine:

            Idle => ready to receive incoming requests
            Active => generating new modified requests based on config to send to fetch unit
        */
        val idle :: queryDescriptors :: waitDescriptors :: active :: Nil = Enum(4)
        val stateReg = RegInit(idle)
        val requestQueue = Module(new Queue(TrapperReq(tlInParams, params), 16, flow=true))
        val outQueue = Module(new Queue(new RequestorFetchUnitPort(inMaxID, outMaxID, params), 16, flow=false)) // prevent stalls
        val baseRequest = Reg(new TLBundleA(tlInParams))
        val ModifiedRequestsSent = WireInit(true.B) // track if we have sent all the necessary requests
        val readyNextReq = Wire(Bool())
        val currentTicket = Reg(UInt(16.W))

                /*
            This will give the start of the physical range that we are in
        */
        val config_physStart = io.Config.EphemeralRegionConfig_PhysStart(requestQueue.io.deq.bits.configMatch)

        /*
            The size will be the same for the allocated ephemeral backing and the physical range
        */
        val config_size = io.Config.EphemeralRegionConfig_Size(requestQueue.io.deq.bits.configMatch)

        /*
            We use this config parameter so we can allocate the physical region set aside into different pieces
        */
        val EphemeralRegionConfig_Start = io.Config.EphemeralRegionConfig_Start(requestQueue.io.deq.bits.configMatch)

        val newReqOffset = (requestQueue.io.deq.bits.BaseRequest.address - config_physStart)(31, 0)
        when(requestQueue.io.deq.fire)
        {
//             SynthesizePrintf(
//                 "[DTU-TRACE trap] req=0x%x physStart=0x%x size=0x%x offset=0x%x backingStart=0x%x config=%d\n",
//                 requestQueue.io.deq.bits.BaseRequest.address,
//                 config_physStart,
//                 config_size,
//                 newReqOffset,
//                 EphemeralRegionConfig_Start,
//                 requestQueue.io.deq.bits.configMatch)
        }

        // This should give us the total size in bytes we need to grab
        val TotalCacheLinesNeeded = RegInit(0.U(8.W))
        val TotalCacheLinesSent = RegInit(0.U(4.W))
        val src_descriptor = RegInit(0.U(log2Ceil(params.nFetchUnits+1).W))
        // Incoming sparse work and outgoing composition are independent roles.
        val incomingComposition = RegInit(false.B)
        val outgoingComposition = RegInit(false.B)
        val downstreamConfig = Reg(UInt(math.max(1, log2Ceil(params.maxConfigs)).W))
        when (requestQueue.io.deq.fire) {
            incomingComposition := requestQueue.io.deq.bits.isComposition
            outgoingComposition := io.Config.Composed(config)
            downstreamConfig := io.Config.ComposedTarget(config)
            assert(requestQueue.io.deq.bits.configMatch === config.U)
            when (requestQueue.io.deq.bits.isComposition) {
                assert(requestQueue.io.deq.bits.src < params.maxConfigs.U)
            }
            when (io.Config.Composed(config)) {
                assert(io.Config.ComposedTarget(config) < params.maxConfigs.U)
            }
        }
        val nDescriptors = RegInit(0.U(8.W))
        nDescriptors := 64.U(7.W) >> io.Config.ColumnWidths
        val backingEphemeralRegionStart = RegInit(0.U(47.W))
        val requestOffset = RegInit(0.U(maxRMEOffsetBitWidth.W))
        backingEphemeralRegionStart := Mux(requestQueue.io.deq.fire, EphemeralRegionConfig_Start, backingEphemeralRegionStart)
        requestOffset := Mux(requestQueue.io.deq.fire, newReqOffset, requestOffset)
        src_descriptor := Mux(requestQueue.io.deq.fire, requestQueue.io.deq.bits.src, src_descriptor)
        when (requestQueue.io.deq.fire)
        {
            //SynthesizePrintf("newReqOffset 0x%x\n", newReqOffset)
        }

        //row := requestRow
        val nDescriptorsSent = RegInit(0.U(8.W))
        val emittedBytes = RegInit(0.U(7.W))
        //val nSentForProcessing = RegInit(0.U(8.W))
        val sentAddrAGU = RegInit(false.B)
        
        //val col = RegInit(0.U(log2Ceil(512 + 1).W))
        val busWidth = 8.U(7.W)

        /* 
            Defaults
        */
      //  io.done := false.B
        stateReg := stateReg
        baseRequest := baseRequest
        requestQueue.io.enq <> io.Trapper.trapperReq  // queue up requests to prevent stalls
        io.Trapper.trapperReq.ready := requestQueue.io.enq.ready
        //currentTicket := 0.U

        io.FetchUnit.valid := false.B // default to false
        //io.FetchUnit.bits.FetchReq.size := log2Ceil(16).U // size is log2(opsize)
        io.FetchUnit.bits.descriptor.baseID := baseRequest.source

         // this will need to be handled differently once we have multiple valuable data in a single cache line
        //io.FetchUnit.bits.descriptor.requestPlacement := TotalCacheLinesSent // FIX LATER
        readyNextReq := stateReg === idle
        requestQueue.io.deq.ready := readyNextReq // start new requests when all of old ones have been sent



        outQueue.io.enq.bits := 0.U.asTypeOf(new RequestorFetchUnitPort(inMaxID, outMaxID, params))
        outQueue.io.enq.valid := false.B

        io.DescriptorClientRequest.valid := false.B
        io.DescriptorClientRequest.bits := 0.U.asTypeOf(io.DescriptorClientRequest.bits)
        io.DescriptorServerResponse.ready := stateReg === waitDescriptors

        io.FetchUnit.bits := outQueue.io.deq.bits
        io.FetchUnit.valid := outQueue.io.deq.valid
        outQueue.io.deq.ready := io.FetchUnit.ready

        val nExtractDesc = 16
        val composedDescriptorValid = RegInit(VecInit(Seq.fill(nExtractDesc)(false.B)))
        val remainingComposedDescriptors = RegInit(0.U(nExtractDesc.W))

        io.agu.extractionDescriptorsValid := composedDescriptorValid
        io.agu.isComposed := incomingComposition

        io.first := io.FetchUnit.bits.descriptor.first
        
        //io.agu.doGen.bits := false.B
        //io.agu.doGen.valid := false.B
        io.agu.offset.ready := false.B
        io.agu.data_size := (1.U << io.Config.ColumnWidths)
        when (io.agu.offset.fire) {
           // SynthesizePrintf("io.agu.data_size %d\n", (1.U << io.Config.ColumnWidths))
        }
        io.agu.offsetAddrFromBase.valid := false.B
        io.agu.offsetAddrFromBase.bits := 0.U
        sentAddrAGU := false.B


        when (requestQueue.io.deq.fire)
        {
            //SynthesizePrintf("sumColWidths %d, en col count %d, requestOffset 0x%x\n", sumColWidths, io.Config.EnabledColumnCount, requestOffset)      
         //   SynthesizePrintf("Generating requests for 0x%x State %d\n", requestQueue.io.deq.bits.BaseRequest.address, stateReg)
        
        }

        when (outQueue.io.deq.valid)
        {
           // SynthesizePrintf("Req for config %d, BaseReq %x,\n", outQueue.io.deq.bits.descriptor.config, outQueue.io.deq.bits.BaseReq.address)
        }




        when ((outQueue.io.deq.valid && !io.FetchUnit.ready) || outQueue.io.count > 0.U)
        {
          //  SynthesizePrintf("[REQUESTOR] valid request cannot be sent to fetch units\n")
        }




        switch(stateReg)
        {
            is (idle)
            {
                nDescriptorsSent := 0.U
                emittedBytes := 0.U
               // nSentForProcessing := 0.U    
                
                
                stateReg := Mux(requestQueue.io.deq.fire, Mux(requestQueue.io.deq.bits.isComposition, queryDescriptors, active), idle)



                baseRequest := requestQueue.io.deq.bits.BaseRequest
               // currentTicket := requestQueue.io.deq.bits.ticket
                io.agu.offsetAddrFromBase.valid := false.B
                io.agu.offsetAddrFromBase.bits := 0.U
               // io.agu.doGen.bits := false.B
                sentAddrAGU := false.B // i think we can go directly to onm,
            }
            is (queryDescriptors) {
                val fetchUnitID = src_descriptor
                val tableSlot   = baseRequest.source

                io.DescriptorClientRequest.valid := true.B
                io.DescriptorClientRequest.bits.TargetServer :=
                    fetchUnitID
                io.DescriptorClientRequest.bits.FetchUnitDescriptorLoc := tableSlot
                io.DescriptorClientRequest.bits.ClientID := config.U

                when (io.DescriptorClientRequest.fire) {
                    assert(fetchUnitID < params.maxConfigs.U)
                }

                stateReg := Mux(
                    io.DescriptorClientRequest.fire,
                    waitDescriptors,
                    queryDescriptors
                )
            }

            is (waitDescriptors)
            {
                stateReg := Mux(io.DescriptorServerResponse.fire, active, waitDescriptors)
                // okay now we need to cache the incoming data, and use this inside active
                val extractionValid = io.DescriptorServerResponse.bits.extractionDescriptorsValid

                when(io.DescriptorServerResponse.fire) {
                    val effectiveMask = Mux(
                        extractionValid.asUInt === 0.U,
                        VecInit(Seq.tabulate(extractionValid.length)(i => (i == 0).B)),
                        extractionValid
                    )
                    composedDescriptorValid := effectiveMask
                    remainingComposedDescriptors := effectiveMask.asUInt
                }
            }

            is (active)
            {
                /*
                    Now since we implement the unroll unit, we only need to fire one time here.
                    The rest of the control will be done inside the AGU
                */
                sentAddrAGU := Mux(sentAddrAGU, true.B, io.agu.offsetAddrFromBase.fire)
                io.agu.offsetAddrFromBase.valid := !sentAddrAGU
                io.agu.offsetAddrFromBase.bits := requestOffset

               // SynthesizePrintf("SentAddrAgu %d\n", sentAddrAGU)

                val P_i_j = io.agu.offset.bits
                val R_i_j = (P_i_j >> 3) * 8.U

                val discard = P_i_j % busWidth
               // val nBeats = divideCeil(((discard)(5,0) + io.Config.ColumnWidths(5,0)), 8.U(6.W))



                val start = P_i_j(5,0)
                val addr_desc_out = P_i_j - start


                val extract_size = io.Config.ColumnWidths // --> hardcode for now!
                // The AGU emits only selected positions, in increasing mask-bit order.
                val placement = Mux(incomingComposition, PriorityEncoder(remainingComposedDescriptors), nDescriptorsSent)


                val sizeField = 6.U //sizeTransaction // need to check this, this should usually turn out fine with col size < 16
                val discardFront = discard
                val busAlignment = ((P_i_j + io.Config.ColumnWidths) % busWidth)


                /*
                    Detection logic for when we have data items that can overlap a cache line
                */
                val isFirst = placement === Mux(incomingComposition, PriorityEncoder(composedDescriptorValid), 0.U)
                val lastComposedPosition = (nExtractDesc - 1).U - PriorityEncoder(Reverse(composedDescriptorValid.asUInt))
                val isLast = placement === Mux(incomingComposition, lastComposedPosition, nDescriptors - 1.U)
                val startAddr = backingEphemeralRegionStart + io.agu.offset.bits
                val endAddr = startAddr + io.Config.ColumnWidths
                val cacheLineEnd = (startAddr & ~(0x3F.U)) + 0x40.U
                val overlapsCacheLine = (isFirst || isLast) && (endAddr >= cacheLineEnd)
                val isFrontHalf = isFirst
                //val discardFrontEffective = Mux(isFrontHalf, discardFront, 0.U)
                //val discardBackEffective  = Mux(isFrontHalf, 0.U, discardBack)
                val done = Wire(Bool())
                done := isLast && outQueue.io.enq.fire


                val sendRequest = Wire(Valid(new TLBundleA(tlOutParams)))
                sendRequest.bits := baseRequest
                sendRequest.bits.address := R_i_j + backingEphemeralRegionStart
                sendRequest.bits.size := sizeField
                sendRequest.valid := true.B // i think since we switch states we can always set this valid
                
                val descriptorOut = Wire(RequestDescriptor(inMaxID, outMaxID, params))
                descriptorOut.baseID := baseRequest.source
                descriptorOut.requestPlacement := placement
                descriptorOut.first := isFirst
                descriptorOut.last := isLast
                descriptorOut.expectedBytes := emittedBytes + (1.U(7.W) << extract_size)
                descriptorOut.done := done
                descriptorOut.dst := Mux(outgoingComposition, DESTINATION.COMPOSITION, DESTINATION.CONTROL_UNIT)
                descriptorOut.targetConfig := downstreamConfig
                descriptorOut.config := config.U
                descriptorOut.ParentSrc := src_descriptor
                descriptorOut.addr := addr_desc_out + backingEphemeralRegionStart
                val extractionDescriptorOut = Wire(ExtractionDescriptor(4))
                extractionDescriptorOut.start := start 
                extractionDescriptorOut.pos := placement
                descriptorOut.size := extract_size 




                outQueue.io.enq.bits.descriptor := descriptorOut
                outQueue.io.enq.bits.extractionDescriptor := extractionDescriptorOut

                outQueue.io.enq.valid := sendRequest.valid && io.agu.offset.valid
                io.agu.offset.ready := sendRequest.valid && outQueue.io.enq.ready

                when (io.agu.offset.fire)
                {
                    SynthesizePrintf("AGU.fire 0x%x\n", io.agu.offset.bits)
                }

                when (outQueue.io.enq.fire)
                {
                    emittedBytes := descriptorOut.expectedBytes
                    //assert(baseRequest.address >= (params.rmeaddress - params.rmeShift).U && baseRequest.address <= (params.rmeaddress - params.rmeShift + params.rmeAddressSize).U)
                   // SynthesizePrintf("outQueue.io.enq.fire %d/%d\n", nDescriptorsSent, nDescriptors)
                    //SynthesizePrintf("[REQUESTOR] size %d, P_i_j %d, R_i_j %d\n", sizeField, P_i_j, R_i_j)
                    //SynthesizePrintf("REQUESTOR nBeats %d for baseReq 0x%x %d\n", nBeats, baseRequest.address, baseRequest.source)
                    //SynthesizePrintf("[REQUESTOR] nBeats %d, discardFront %d, discardBack %d\n", nBeats, discardFront, discardBack)
                   // SynthesizePrintf("[REQUESTOR] sent %d/%d\n", nDescriptorsSent, nDescriptors)
                    //SynthesizePrintf("[REQUESTOR] nSentForProcessing %d\n", nSentForProcessing)
                }

                // Advance only on an emitted address; no cycles are spent on mask holes.
                nDescriptorsSent := nDescriptorsSent + io.agu.offset.fire
                when (io.agu.offset.fire && incomingComposition) {
                    remainingComposedDescriptors := remainingComposedDescriptors & (remainingComposedDescriptors - 1.U)
                }

                stateReg := Mux(isLast && io.agu.offset.fire, idle, stateReg)

            }
        }
        

}
