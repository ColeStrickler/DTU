package subsystem.rme
import chisel3._
import chisel3.util._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import freechips.rocketchip.tilelink.TLBundleA
import freechips.rocketchip.regmapper._
import freechips.rocketchip
import org.chipsalliance.cde.config.{Parameters, Field, Config}
import freechips.rocketchip.diplomacy.BufferParams.flow
import freechips.rocketchip.tilelink.TLMessages.AccessAck
import freechips.rocketchip.tilelink.TLMessages.AccessAckData
import freechips.rocketchip.diplomacy.{AddressRange, LazyModule, LazyModuleImp}
import freechips.rocketchip.resources.HasReservedAddressRange
import freechips.rocketchip.subsystem.{BaseSubsystem, MBUS, Attachable}
import freechips.rocketchip.subsystem._
import freechips.rocketchip.subsystem.Attachable
import _root_.subsystem.rme.ConditionalDemuxD
import _root_.subsystem.rme.ConditionalDemuxA
import chisel3.util.RRArbiter
import _root_.subsystem.rme.FetchUnitRME
import _root_.subsystem.rme._
import freechips.rocketchip.util.SeqToAugmentedSeq
import agu._
import _root_.subsystem.rme.{DTUCachedRegionManager, DTUUncachedRegion}

case class RelMemParams (
    regaddress: Int = 0x3000000,
    rmeaddress: BigInt =     0x100000000L,
    rmeAddressSize: BigInt =  0x80000000L,
    controlBeatBytes : Int = 8,
    nFetchUnits : Int = 128, // total request-table entries, partitioned across configs
    inBoundXbar : Option[TLXbar] = None,
    withPerfCounter : Boolean = false,
    maxConfigs : Int = 4,
    maxDataSize : Int = 3, // 2^maxDataSize --> same as TL.A.size
    nPackersPerConfig: Seq[Int] = Seq.empty, // empty selects two packers per config
) {
    require(maxConfigs > 0)
    require(nFetchUnits >= maxConfigs, "Each config needs at least one fetch entry")
    require(nPackersPerConfig.isEmpty || nPackersPerConfig.size == maxConfigs,
      "nPackersPerConfig must contain one count per config")
    val packerCounts: Seq[Int] =
      if (nPackersPerConfig.isEmpty) Seq.fill(maxConfigs)(8) else nPackersPerConfig
    require(packerCounts.forall(_ > 0), "Each config needs at least one packer")

    def fetchEntries(config: Int): Int =
      nFetchUnits / maxConfigs + (if (config < nFetchUnits % maxConfigs) 1 else 0)
    def fetchOffset(config: Int): Int =
      config * (nFetchUnits / maxConfigs) + math.min(config, nFetchUnits % maxConfigs)
}

case object RMEKey extends Field[Option[RelMemParams]](None)









class RME(params: RelMemParams)(implicit p: Parameters) extends LazyModule
{

    val addr = Seq(AddressSet(params.rmeaddress, params.rmeAddressSize-1))
    
    val device = new SimpleDevice("relmem",Seq("ku-csl,relmem")) with HasReservedAddressRange {
    
    }
    
    

    
    /*
      We need this to reserve an address range in the device tree 
      -> This required modifications to the device tree generation. See RocketChip fork
    */
    ResourceBinding {
      Resource(device, "reserved").bind(ResourceAddress(addr, rocketchip.resources.ResourcePermissions(true, true, true, false, true)))
    }

    
    val maxRMEOffsetBitWidth = log2Ceil(params.rmeAddressSize)
    
    
  val node = TLAdapterNode()

  val agu_vec = Seq.tabulate(params.maxConfigs) { i =>
    LazyModule(new AGUTop(new AGUParams2, i, maxRMEOffsetBitWidth))
  }


  

  val device2 = new SimpleDevice("dtu_region", Seq("dturegion")) with HasReservedAddressRange {

  }
  //val mdev = new MemoryDevice with HasReservedAddressRange
  

  val beatBytes = 32
  val maxDRAM = math.pow(2, 33).toLong
  val addr2 = AddressSet.misaligned(maxDRAM, (BigInt(1) << 47) - maxDRAM)
  // ResourceBinding {
  //  Resource(device2, "reserved").bind(ResourceAddress(addr2, rocketchip.resources.ResourcePermissions(true, true, false, true, true)))
  //}

  val toLLCNode = TLClientNode(Seq(
    TLMasterPortParameters.v1(
      Seq(
        TLMasterParameters.v1(
          name = "DTUToLLC",
          sourceId = IdRange(0, params.nFetchUnits),
        )
      )
    )
  ))

  


  val dtu_cached_region = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(TLManagerParameters(
    address = addr2,
    regionType = RegionType.UNCACHED,
    //resources = mdev.reg,
    executable = true,
    supportsGet = TransferSizes(64, 64),
    supportsPutFull = TransferSizes(64, 64),
    supportsPutPartial = TransferSizes(64, 64),
    //supportsAcquireB = TransferSizes(64, 64), // cache cork should save us
    //supportsAcquireT = TransferSizes(64, 64),// cache cork should save us
    fifoId = Some(0))), beatBytes = beatBytes /*,endSinkId = 1*/ )))
 // val dtu_uncached_region = LazyModule(new DTUUncachedRegion)


    

    def UnmaskedAddress(addr: UInt) : UInt = {
        val unmaskedAddr = addr + ((params.rmeAddressSize + 1)/2).U
        unmaskedAddr
    }

    val ctlnode = TLRegisterNode(
        address     = Seq(AddressSet(params.regaddress, 0xfff)),
        device      = device,
        concurrency = 1, // Only one flush at a time (else need to track who answers)
        beatBytes   = params.controlBeatBytes)
     

    
    
  //println("\n\n\n\nUsing relational memory engine\n\n\n\n")
  lazy val module = new Impl
  class Impl extends LazyModuleImp(this) {
    val nClients = node.in.length
   // println(s"Number of edges into RME: $nClients\n")
    //require(nClients == 1)
   // val aguModule = agu.module  // hardware instance of AGUTop

    val io = IO(new Bundle {
      val DTU_DirectoryIOIn = Valid(UInt(48.W))
      val DTU_DirectoryIOOut = Flipped(Valid(Bool()))
    })


    val config = Wire(RMEConfigPortIO(params))
     // Registers



        
        val r_RowSize = RegInit(0.U(32.W))
        val r_RowCount = RegInit(0.U(32.W))
        val r_EnabledColumnCount = RegInit(0.U(4.W))
        val r_ColumnWidths = RegInit(2.U(3.W)) //  width = 2^n
        val r_ColumnOffsets = RegInit(VecInit(Seq.fill(15)(0.U(7.W))))
        val r_FrameOffset = RegInit(0.U(32.W))
        val r_Reset = RegInit(false.B)
        val r_EnableRME = RegInit(false.B)
        val r_composed = RegInit(VecInit(Seq.fill(params.maxConfigs)(false.B)))
        val r_composedTarget = RegInit(VecInit(Seq.fill(params.maxConfigs)(0.U(log2Ceil(params.maxConfigs).W))))


        val perfDTU = RegInit(0.U(64.W)) // track total DTU requests
        val perfNonDTU = RegInit(0.U(64.W)) // track normal memory requests
        val perfPrefetchUnit = RegInit(0.U(64.W)) // track prefetch unit traffic
        val perfLLCPort = RegInit(0.U(64.W))



        val r_FetchFullStall =      if (params.withPerfCounter) Some(RegInit(0.U(64.W))) else None
        val r_FetchToCtrlStall =    if (params.withPerfCounter) Some(RegInit(0.U(64.W))) else None
        val r_FetchToMemoryStall =  if (params.withPerfCounter) Some(RegInit(0.U(64.W))) else None
        val r_CtrlToTrapperStall =  if (params.withPerfCounter) Some(RegInit(0.U(64.W))) else None
        val r_ReqDescFullStall =     if (params.withPerfCounter) Some(RegInit(0.U(64.W))) else None
        val r_EphemeralRegionConfig_Start = RegInit(VecInit(Seq.fill(params.maxConfigs)(params.rmeaddress.U(47.W))))
        val r_EphemeralRegionConfig_Size = RegInit(VecInit(Seq.fill(params.maxConfigs)(0.U(log2Ceil(params.rmeAddressSize).W))))
        val r_EphemeralRegionConfig_PhysStart = RegInit(VecInit(Seq.fill(params.maxConfigs)(0.U(47.W))))



        def CheckConfigHit(addr: UInt) : UInt = {
            //val hitIndex = Wire(0.U(log2Ceil(params.maxConfigs).W))
            val hits = (0 until params.maxConfigs).map { i =>
              val start = r_EphemeralRegionConfig_Start(i)
              val size  = r_EphemeralRegionConfig_Size(i)
              (addr >= start) && (addr < (start + size))
            }
            val numHits = PopCount(VecInit(hits)) // counts how many are true
            assert(numHits > 0.U, "Address matches less than one ephemeral region!")
            assert(numHits === 1.U, "Address matches more than one ephemeral region!")

            val hitIndex = PriorityEncoder(hits)
            hitIndex
        }

      // println(s"params.withPerfCounter = ${params.withPerfCounter}")
       //require(params.withPerfCounter, "Performance counters must be enabled for this code to run.")

        
        val perfCounters =  if (params.withPerfCounter) {
        
          val stall_fetch_full = Seq((0xf00) -> Seq(RegField(r_FetchFullStall.get.getWidth, r_FetchFullStall.get, RegFieldDesc("FetchFullStall", "FetchFullStall"))))
          val stall_fetchToControl = Seq((0xf08) -> Seq(RegField(r_FetchToCtrlStall.get.getWidth, r_FetchToCtrlStall.get, RegFieldDesc("FetchToCtrlStall", "FetchToCtrlStall"))))
          val stall_fetchToMemory = Seq((0xf10) -> Seq(RegField(r_FetchToMemoryStall.get.getWidth, r_FetchToMemoryStall.get, RegFieldDesc("FetchToMemoryStall", "FetchToMemoryStall"))))
          val stall_CtrlToTrapper = Seq((0xf18) -> Seq(RegField(r_CtrlToTrapperStall.get.getWidth, r_CtrlToTrapperStall.get, RegFieldDesc("CtrlToTrapperStall", "CtrlToTrapperStall"))))
          val stall_reqToFetch = Seq((0xf20) -> Seq(RegField(r_ReqDescFullStall.get.getWidth, r_ReqDescFullStall.get, RegFieldDesc("ReqDescFullStall", "ReqDescFullStall"))))
          val ret = stall_fetch_full ++ stall_fetchToControl ++ stall_fetchToMemory ++ stall_CtrlToTrapper ++ stall_reqToFetch
          ret
        }
        else {
          Seq()
        }
                

      val mmio_Enable = Seq((0x00) -> Seq(RegField(r_EnableRME.getWidth, r_EnableRME, RegFieldDesc("enableRME", "enableRME"))))
      val mmio_RowSize = Seq((0x10) -> Seq(RegField(r_RowSize.getWidth, r_RowSize, RegFieldDesc("RowSize", "RowSizeRME"))))
      val mmio_RowCount = Seq((0x20) -> Seq(RegField(r_RowCount.getWidth, r_RowCount, RegFieldDesc("RowCount", "RowCountRME"))))
      val mmio_EnabledColumnCount = Seq((0x30) -> Seq(RegField(r_EnabledColumnCount.getWidth, r_EnabledColumnCount, RegFieldDesc("EnabledColumnCount", "EnabledColumnCountRME"))))
      val mmio_ColumnWidth = Seq((0x40) -> Seq(RegField(r_ColumnWidths.getWidth, r_ColumnWidths, RegFieldDesc(s"ColumnWidth", "ColumnWidth"))))
      val mmio_ColumnOffsets = r_ColumnOffsets.zipWithIndex.map {case (reg, i) => 
          (i * 0x10 + 0x48) -> Seq(RegField(reg.getWidth, reg, RegFieldDesc(s"ColumnOffset${i}", "ColumnOffset")))    
      }
      val mmio_FrameOffset = Seq((15 * 0x10 + 0x48) -> Seq(RegField(r_FrameOffset.getWidth, r_FrameOffset, RegFieldDesc("FrameOffset", "FrameOffset"))))
      val mmio_Reset = Seq((16 * 0x10 + 0x48) -> Seq(RegField(r_Reset.getWidth, r_Reset, RegFieldDesc("RMEReset", "RmeReset"))))
         /*
                    
            val config_physStart = io.Config.EphemeralRegionConfig_PhysStart(matchedConfig)
            val config_size = io.Config.EphemeralRegionConfig_Size(matchedConfig)
            val EphemeralRegionConfig_Start = io.Config.EphemeralRegionConfig_Start(matchedConfig)


            From these we get the offset via --> offset = TLInA.bits.addr - config_physStart


            EphemeralRegionConfig_Start is the base of the data region that we update through. We use these so we can have an allocator
            split up the region. With the absolute offset we can calculate the offsets of the data pieces that and add those onto
            EphemeralRegionConfig_Start. 

            we can just simply pass in the matched config to the Requestor
        
        */


      val mmio_EphemeralConfigStart = r_EphemeralRegionConfig_Start.zipWithIndex.map {case (reg, i) => 
          (i * 0x8 + 0x400) -> Seq(RegField(reg.getWidth, reg, RegFieldDesc(s"r_EphemeralRegionConfig_Start${i}", "r_EphemeralRegionConfig_Start")))    
      }
      val mmio_EphemeralConfigSize  = r_EphemeralRegionConfig_Size.zipWithIndex.map {case (reg, i) => 
          (i * 0x8 + params.maxConfigs*0x8 + 0x400) -> Seq(RegField(reg.getWidth, reg, RegFieldDesc(s"r_EphemeralRegionConfig_Size${i}", "r_EphemeralRegionConfig_Size")))    
      }

      val mmio_EphemeralRegionConfig_PhysStart = r_EphemeralRegionConfig_PhysStart.zipWithIndex.map {case (reg, i) => 
          (i * 0x8 + 2*params.maxConfigs*0x8 + 0x400) -> Seq(RegField(reg.getWidth, reg, RegFieldDesc(s"r_EphemeralRegionConfig_PhysStart${i}", "r_EphemeralRegionConfig_PhysStart")))    
      }
      val mmio_composed = r_composed.zipWithIndex.map {case (reg, i) =>
          (i * 0x8 + 3*params.maxConfigs*0x8 + 0x400) -> Seq(RegField(reg.getWidth, reg, RegFieldDesc(s"r_composed${i}", "r_composed")))
      }
      val mmio_composedTarget = r_composedTarget.zipWithIndex.map {case (reg, i) =>
          (i * 0x8 + 4*params.maxConfigs*0x8 + 0x400) -> Seq(RegField(reg.getWidth, reg, RegFieldDesc(s"r_composedTarget${i}", "r_composedTarget")))
      }



      
      val dtu_access_reg = Seq((0xf00) -> Seq(RegField(perfDTU.getWidth, perfDTU, RegFieldDesc("perfDTU", "perfDTU"))))
      val nondtu_access_reg = Seq((0xf08) -> Seq(RegField(perfNonDTU.getWidth, perfNonDTU, RegFieldDesc("perfNonDTUl", "perfNonDTU"))))
      val prefetch_access_reg = Seq((0xf10) -> Seq(RegField(perfPrefetchUnit.getWidth, perfPrefetchUnit, RegFieldDesc("perfPreDTU", "perfPreDTU"))))
      val llcport_access_reg = Seq((0xf18) -> Seq(RegField(perfLLCPort.getWidth, perfLLCPort, RegFieldDesc("perfLLCPort", "perfLLCPort"))))



      val mmreg = mmio_Enable ++ mmio_RowSize ++ mmio_RowCount ++ mmio_EnabledColumnCount ++ 
                  mmio_ColumnWidth ++ mmio_ColumnOffsets ++ mmio_FrameOffset ++ mmio_Reset ++ perfCounters ++
                  mmio_EphemeralConfigStart ++ mmio_EphemeralConfigSize ++ mmio_EphemeralRegionConfig_PhysStart ++ mmio_composed ++ mmio_composedTarget ++ dtu_access_reg ++ nondtu_access_reg ++ prefetch_access_reg ++ llcport_access_reg
      val regmap = ctlnode.regmap(mmreg: _*)
      mmreg.foreach { case (addr, fields) =>
          //  println(f"DTU MMIO reg @ 0x$addr%x : ${fields.map(_.desc.get.name).mkString(", ")}")
      }

      config.RowSize := r_RowSize
      config.RowCount := r_RowCount
      config.EnabledColumnCount := r_EnabledColumnCount
      config.FrameOffset := r_FrameOffset
      config.ColumnWidths := r_ColumnWidths
      config.Enabled := r_EnableRME
      config.EphemeralRegionConfig_PhysStart := r_EphemeralRegionConfig_PhysStart
      config.EphemeralRegionConfig_Size := r_EphemeralRegionConfig_Size
      config.EphemeralRegionConfig_Start := r_EphemeralRegionConfig_Start
      config.Composed := r_composed
      config.ComposedTarget := r_composedTarget

      for (i <- 0 until r_ColumnOffsets.length)
      {
          config.ColumnOffsets(i) := r_ColumnOffsets(i)
      }

     //SynthesizePrintf("rowsize: %d\n", r_RowSize)
      when (r_Reset) // Synchronous High Reset
      {
          // r_Reset := false.B --> we will make software toggle the reset
          r_EnableRME := false.B
          r_RowSize := 0.U
          r_RowCount := 0.U
          r_EnabledColumnCount := 0.U
          r_FrameOffset := 0.U
          r_ColumnWidths := 0.U
          for (i <- 0 until 15)
          { 
              r_ColumnOffsets(i) := 0.U
          }

          r_composed.map{composed => composed := false.B}


      }

    for (i <- 1 until nClients)
    {
      val (out, out_edge) = node.out(i)
      val (in, in_edge) = node.in(i)
      val outParams = out_edge.bundle
      val inParams = in_edge.bundle
      out <> in 
    }



        // Assign IO

        
      val i = 0

        //when (r_EnableRME)
        //{
        //    SynthesizePrintf("RME Enabled\n")
        //}
        


     // println("MAPPING RME CONTROL REGISTERS")
      // MMIO Register Mapping
      
      val (out, out_edge) = node.out(i)
      val (in, in_edge) = node.in(i)
      val outParams = out_edge.bundle
      val inParams = in_edge.bundle

      val (cachedRegionIn, cachedRegionEdge) = dtu_cached_region.in(i)
      val cachedParams = cachedRegionEdge.bundle

      val inMaxID = (math.pow(2, cachedParams.sourceBits)-1).toInt
      val outMaxID = (math.pow(2, outParams.sourceBits)-1).toInt

     // println(f"\n\ninMaxID ${inMaxID} ${cachedParams.sourceBits} outMaxID ${outMaxID} bits ${outParams.sourceBits} ${inParams.sourceBits}\n\n")

      out.b <> in.b
      out.c <> in.c
      out.e <> in.e
      //println(s"Client #$i Name: ${in_edge.client.clients(0).name}")
     // println(s"source out bits ${out.a.bits.source.getWidth}\n")
      //val inDBeats = in_edge.numBeats(in.d.bits)
      //val demux = Module(new ConditionalDemuxA(inParams))
      //val rme_in_queue = Module(new Queue(new TLBundleA(inParams), 128, flow=false))
      //val rme_reply_queue = Module(new Queue(new TLBundleD(inParams), 128, flow=false))
      
      //val ConfigPort = new ConfigurationPortRME(params, device, i)
      val trapper = Module(new TrapperRME(params, cachedRegionEdge, out_edge, in, i))
      val requestors = VecInit(Seq.tabulate(params.maxConfigs){i => 
        val req = Module(new RequestorRME(params, cachedRegionEdge, out_edge, out, i))
        req.io
        })

            val prefetch_units =  VecInit(Seq.tabulate(params.maxConfigs){i => 
        val pre = Module(new PreFetchUnitRME(params, cachedRegionEdge, out_edge, out, i))
        pre.io
      })


      requestors.zipWithIndex.foreach{ case (req, i) =>
          req.agu <> agu_vec(i).module.io.reqIO
      }
      agu_vec.zipWithIndex.foreach { case (agu, i) =>
        agu.module.io.prefetchIO <> prefetch_units(i).Requestor
      }
      




      val fetch_units = Seq.tabulate(params.maxConfigs) { configIndex =>
        Module(new FetchUnitRME(params, out_edge, cachedRegionEdge, toLLCNode.out(0)._2, configIndex))
      }



      val control_unit = Module(new ControlUnitRME(params, out_edge, cachedRegionEdge, i))
      val replyFromDRAMDemux = Module(new ConditionalDemuxD(out_edge.bundle))  
      //when (in.d.fire)
      //{
      //  SynthesizePrintf("in.d.fire\n")
      //}
      /*
        Input and output of RME
      */
      //val isRMERequest = ToRME(in.a.bits.address) && (in.a.bits.opcode === TLMessages.Get) && config.Enabled
      //val isWritebackToRME = ToRME(in.a.bits.address) && !(in.a.bits.opcode === TLMessages.Get)
      //val demux = Module(new toRMEConditionalDemuxA(in_edge.bundle, params))
      //demux.io.dataIn <> in.a
      //demux.io.sel := isRMERequest && !isWritebackToRME 
      //demux.io.isWriteback := false.B //isWritebackToRME && config.Enabled
      //trapper.io.TLInA <> demux.io.outB
      //trapper.io.TLInA.bits.address := UnmaskedAddress(demux.io.outB.bits.address)
      

      val dtu_cached_in_a = Wire(Decoupled(new TLBundleA(cachedParams)))




    
    dtu_cached_in_a.bits  := cachedRegionIn.a.bits
    dtu_cached_in_a.valid := cachedRegionIn.a.valid
    cachedRegionIn.a.ready := dtu_cached_in_a.ready


    /*
      TRAPPER ROUTING LOGIC
    */
    val trapperInInternalArb = Module(new RRArbiter(
      TrapperInboundRequestIO(cachedParams, params), params.maxConfigs+1
    ))

    trapperInInternalArb.io.in(params.maxConfigs).bits.InternalFetchUnitSrc := (params.maxConfigs).U // set it to the highest so we can keep config bits inside request descriptors
    trapperInInternalArb.io.in(params.maxConfigs).bits.isComposition := false.B
    trapperInInternalArb.io.in(params.maxConfigs).bits.targetConfig := 0.U
    trapperInInternalArb.io.in(params.maxConfigs).bits.TLInA := dtu_cached_in_a.bits
    trapperInInternalArb.io.in(params.maxConfigs).valid := dtu_cached_in_a.valid
    dtu_cached_in_a.ready := trapperInInternalArb.io.in(params.maxConfigs).ready 
    val trapperToFetchBitVec = fetch_units.zipWithIndex.map { case (fu, i) =>
      val trapperSelected = trapper.io.InternalFetchUnitReply.bits.InternalFetchUnitSrc === i.U
      trapperInInternalArb.io.in(i) <> fu.io.TrapperOutReq
      fu.io.TrapperInReply.valid := trapper.io.InternalFetchUnitReply.valid && trapperSelected
      fu.io.TrapperInReply.bits := trapper.io.InternalFetchUnitReply.bits
      trapperSelected && fu.io.TrapperInReply.ready
    }
    trapper.io.InternalFetchUnitReply.ready := trapperToFetchBitVec.reduce(_ || _)


    //trapperArb.io.in(1) <> other_cached_in_a

    trapper.io.Config := config
    trapper.io.InA <> trapperInInternalArb.io.out
    cachedRegionIn.d <> trapper.io.TLInD



       in.d <> replyFromDRAMDemux.io.outA
  
      replyFromDRAMDemux.io.dataIn <> out.d
      //fetch_unit.io.inReply <> replyFromDRAMDemux.io.outB
     // SynthesizePrintf("Cycle");
   
      //when (in.a.fire)
      //{
      //  SynthesizePrintf(s"in.a.fire ${in.a.fire} 0x%x\n", in.a.bits.address)
      //}   

      
      //when (in.d.fire)
      //{
      //  SynthesizePrintf("in.d.fire\n")
      //}

      //when (out.a.fire)
      //{
      //  SynthesizePrintf("out.a.fire\n")
      //}
      //when (out.d.fire)
      //{
      //  SynthesizePrintf("out.d.fire\n")
      //}
      /*
        Fetch Unit broadcast 
      */
      // route back through RME for processing if fetch unit holds same source ID as the reply from DRAM
      val replySelectorCond = out.d.bits.source > (outMaxID - params.nFetchUnits).U

      replyFromDRAMDemux.io.sel := replySelectorCond // if any conditions are true, broadcast to fetch units
      replyFromDRAMDemux.io.outB.ready := false.B // default 

      val dramReplyEntry = outMaxID.U - replyFromDRAMDemux.io.outB.bits.source
      fetch_units.zipWithIndex.foreach { case (fetch, configIndex) =>
        val offset = params.fetchOffset(configIndex)
        val ownsReply = dramReplyEntry >= offset.U &&
          dramReplyEntry < (offset + params.fetchEntries(configIndex)).U
        fetch.io.inReply.bits := replyFromDRAMDemux.io.outB.bits
        fetch.io.inReply.valid := replyFromDRAMDemux.io.outB.valid && ownsReply
        when (ownsReply) { replyFromDRAMDemux.io.outB.ready := fetch.io.inReply.ready }
      }


      //when (out.d.fire)
      //{
      //  SynthesizePrintf("dram resp %d\n", in.d.bits.source)
      //}


      perfDTU := perfDTU + PopCount(VecInit(fetch_units.map(_.io.OutReq.fire)))
      perfNonDTU := perfNonDTU + (in_edge.first(in.a) && in.a.fire).asUInt


      // Either from trapper or directly from DRAM if not an rme request
      //TLArbiter.robin(in_edge, in.d, replyFromDRAMDemux.io.outA)
      in.d <> replyFromDRAMDemux.io.outA
      //println(s"replyFromDRAMDemux ${in.d.bits.data.getWidth} ${replyFromDRAMDemux.io.outA.bits.data.getWidth}")

      //when (in.d.fire) {
      //  SynthesizePrintf("in.d.fire 0x%x \n", in.d.bits.data)
      //}


      // Outgoing arbiter for passthrough and RME requests
      val fetch_unit_outbound = fetch_units.map(_.io.OutReq) //fetch_units.map(fetch_unit => fetch_unit.OutReq)
      TLArbiter.robin(out_edge, out.a, (Seq(in.a) ++ fetch_unit_outbound):_*) // we have to pass as a single Seq i guess
      
     


      /*
        Connections between RME modules


        We can just use trapper.io.Requestor.trapperReq.bits.configMatch to route to the correct one
      */

      val config_hit = trapper.io.Requestor.trapperReq.bits.configMatch
      
      trapper.io.Requestor.trapperReq.ready := false.B
      requestors.zipWithIndex.foreach { case  (req, i) => 
        req.Trapper.trapperReq.valid := false.B // default
        req.Trapper.trapperReq.bits := Mux(config_hit === i.U, trapper.io.Requestor.trapperReq.bits, 0.U.asTypeOf(trapper.io.Requestor.trapperReq.bits))

        when (config_hit === i.U)
        {
          trapper.io.Requestor.trapperReq.ready := req.Trapper.trapperReq.ready
          req.Trapper.trapperReq.valid := trapper.io.Requestor.trapperReq.valid
        }

      }



      /*
        [TRAPPER := CONTROL UNIT]
      */
        trapper.io.ControlUnit <> control_unit.io.TrapperPort
        
      

      requestors.foreach { req =>
        req.Config := config
      }

      val descriptorRouter = Module(new DescriptorRouter(params))
      requestors.zipWithIndex.foreach { case (req, client) =>
        descriptorRouter.io.ClientRequests(client) <> req.DescriptorClientRequest
        req.DescriptorServerResponse <> descriptorRouter.io.ClientResponses(client)
      }
      fetch_units.zipWithIndex.foreach { case (fetch, server) =>
        fetch.io.DescriptorClientRequest <> descriptorRouter.io.ServerRequests(server)
        descriptorRouter.io.ServerResponses(server) <> fetch.io.DescriptorServerResponse
      }


      // Each pipeline arbitrates only its own demand and prefetch descriptors.
      // Reserve the actual packer when the first demand descriptor is accepted,
      // including the downstream arbiter/directory/fetch readiness in that event.
      val localRequestArbs = Seq.tabulate(params.maxConfigs) { configIndex =>
        val arb = Module(new RRArbiter(requestors.head.FetchUnit.bits.cloneType, 2))
        val allocation = Module(new PackerAllocationGate(params, inMaxID, outMaxID, configIndex))
        allocation.io.Request <> requestors(configIndex).FetchUnit
        arb.io.in(0) <> allocation.io.Out
        control_unit.io.PackerAllocation(configIndex) <> allocation.io.Allocation
        arb.io.in(1) <> prefetch_units(configIndex).FetchUnit.ToFetchUnit
        arb
      }
      perfPrefetchUnit := perfPrefetchUnit + PopCount(VecInit(
        localRequestArbs.map(_.io.in(1).fire)))

      val directory = Module(new FetchDirectoryArbiter(params, inMaxID, outMaxID))
      io.DTU_DirectoryIOIn <> directory.io.DirectoryRequest
      directory.io.DirectoryResponse <> io.DTU_DirectoryIOOut
      fetch_units.zipWithIndex.foreach { case (fetch, configIndex) =>
        fetch.io.Config := config
        directory.io.Requests(configIndex) <> localRequestArbs(configIndex).io.out
        fetch.io.Requestor <> directory.io.ToFetch(configIndex)
        fetch.io.IncomingReqInCache := directory.io.CacheHit(configIndex)
      }

      val (toLLC, toLLCEdge) = toLLCNode.out(0)
      TLArbiter.robin(toLLCEdge, toLLC.a, fetch_units.map(_.io.LLCOutReq):_*)
      toLLC.d.ready := false.B
      fetch_units.zipWithIndex.foreach { case (fetch, configIndex) =>
        val offset = params.fetchOffset(configIndex)
        val ownsReply = toLLC.d.bits.source >= offset.U &&
          toLLC.d.bits.source < (offset + params.fetchEntries(configIndex)).U
        fetch.io.LLCInReply.bits := toLLC.d.bits
        fetch.io.LLCInReply.valid := toLLC.d.valid && ownsReply
        when (ownsReply) { toLLC.d.ready := fetch.io.LLCInReply.ready }
      }
      when (toLLC.d.valid) { assert(toLLC.d.bits.source < params.nFetchUnits.U) }
      when (toLLC.a.fire) { perfLLCPort := perfLLCPort + 1.U }

      // Fetch outputs already consult their own bank's admission queries, so a
      // blocked config cannot take ownership of the shared control-unit input.
      val returnArb = Module(new RRArbiter(fetch_units.head.io.ControlUnit.bits.cloneType, params.maxConfigs))
      fetch_units.zipWithIndex.foreach { case (fetch, configIndex) =>
        returnArb.io.in(configIndex) <> fetch.io.ControlUnit
        control_unit.io.PackerAdmission(configIndex) <> fetch.io.PackerAdmission
        fetch.io.PrefetchReady := VecInit(prefetch_units.map(_.FetchUnit.ToPre.ready))
        prefetch_units(configIndex).FetchUnit.ToPre <> fetch.io.Prefetch.ToPre
        when (fetch.io.ControlUnit.valid) {
          assert(fetch.io.ControlUnit.bits.reqTableEntry.descriptor.config === configIndex.U)
        }
        when (fetch.io.Prefetch.ToPre.valid) {
          assert(fetch.io.Prefetch.ToPre.bits.config === configIndex.U)
        }
      }
      control_unit.io.FetchUnitPort <> returnArb.io.out


  }
}

trait CanHaveRME extends {
  val rme: Option[RME]
  val dtu_uncached_region : Option[DTUUncachedRegion]
}




class WithRME() extends Config((site, here, up) => {
  case RMEKey => Some(RelMemParams())
})

trait CanHavePeripheryRME { this: BaseSubsystem =>
  private val portName = "dram-bru"
  val pbus = locateTLBusWrapper(PBUS)
  val mbus = locateTLBusWrapper(MBUS)
  val fbus = locateTLBusWrapper((FBUS))
  val sbus = locateTLBusWrapper(SBUS)


  val rme = p(RMEKey) match {
    case Some(params) => {
      //pbus.coupleTo(portName) {
      //  mbus.rme.get.ctlnode := 
      //  TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }
      //mbus.rme.get.agu_vec.foreach{ agu => 
      //  pbus.coupleTo(portName) {
      //    agu.ctlnode := 
      //    TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ 
      //  }
      //}
      //mbus.coupleTo("dtu_cached_region") {
      //  mbus.rme.get.dtu_cached_region := TLFragmenter(mbus.beatBytes, mbus.blockBytes) := _
      //}
      
      //pbus.coupleTo(portName) {
      //  sbus.rme.get.ctlnode := 
      //  TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ }
      //sbus.rme.get.agu_vec.foreach{ agu => 
      //  pbus.coupleTo(portName) {
      //    agu.ctlnode := 
      //    TLFragmenter(pbus.beatBytes, pbus.blockBytes) := _ 
      //  }
      //}
      //sbus.coupleTo("dtu_cached_region") {
      //  sbus.rme.get.dtu_cached_region := TLFragmenter(mbus.beatBytes, mbus.blockBytes) := _
      //}
      
    //val uncached = LazyModule(new DTUUncachedRegion)

    
    //sbus.coupleTo("dtu_uncached") {
    //  mbus.dtu_uncached_region.get.cpuNode := 
    //  TLBuffer(1)  :=  _
    //}
      // Connect uncached region to memory bus (MBUS) := TLFragmenter(mbus.beatBytes, mbus.blockBytes, holdFirstDeny=true)

   // mbus.coupleFrom("simple_uncached_region_mem") { _ := mbus.dtu_uncached_region.get.memNode }
          
    None
      //mbus.rme.get
    }
    case None => None
}
  }
