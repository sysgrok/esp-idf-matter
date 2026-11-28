//! An example utilizing the `MatterStack` struct over Thread.
//!
//! As the name suggests, this Matter stack assembly uses Thread as the main transport,
//! and thus BLE for commissioning.
//!
//! If you want to use Ethernet, run the stack with `run_eth` instead.
//! If you want to use non-concurrent commissioning, call `run_thread_no_coex` instead of `run_thread`
//! and provision a higher `BUMP_SIZE` because the non-concurrent commissioning currently has a much-higher
//! memory requirements on the futures' sizes (but lower memory requirements inside ESP-IDF).
//! (Note: Alexa does not work (yet) with non-concurrent commissioning.)
//!
//! The example implements a fictitious Light device (an On-Off Matter cluster).
#![allow(unexpected_cfgs)]
#![recursion_limit = "256"]

fn main() -> Result<(), anyhow::Error> {
    #[cfg(any(esp32c6, esp32h2, esp32s31))]
    {
        example::main()
    }

    #[cfg(not(any(esp32c6, esp32h2, esp32s31)))]
    panic!("This example is only supported on ESP32-C6 and ESP32-H2 chips. Please select a different example or target.");
}

#[cfg(any(esp32c6, esp32h2, esp32s31))]
mod example {
    use core::pin::pin;

    use alloc::sync::Arc;

    use rs_matter_espidf::init_async_io;
    use rs_matter_espidf::matter::crypto::{default_crypto, Crypto};
    use rs_matter_espidf::matter::dm::clusters::app::on_off::test::TestOnOffDeviceLogic;
    use rs_matter_espidf::matter::dm::clusters::app::on_off::{self, OnOffHandler, OnOffHooks};
    use rs_matter_espidf::matter::dm::clusters::desc::{self, ClusterHandler as _, DescHandler};
    use rs_matter_espidf::matter::dm::devices::test::{
        DAC_PRIVKEY, TEST_DEV_ATT, TEST_DEV_COMM, TEST_DEV_DET,
    };
    use rs_matter_espidf::matter::dm::devices::DEV_TYPE_ON_OFF_LIGHT;
    use rs_matter_espidf::matter::dm::endpoints::ROOT_ENDPOINT_ID;
    use rs_matter_espidf::matter::dm::{Async, Dataver, EmptyHandler, Endpoint, Node};
    use rs_matter_espidf::matter::persist::{DummyKvBlobStore, VENDOR_KEYS_START};
    use rs_matter_espidf::matter::stack::wireless::BTP_BUMP_SIZE;
    use rs_matter_espidf::matter::stack::MatterStack;
    use rs_matter_espidf::matter::utils::init::InitMaybeUninit;
    use rs_matter_espidf::matter::{clusters, devices, root_endpoint};
    use rs_matter_espidf::sw_diag::EspSwDiag;
    use rs_matter_espidf::wireless::{EspMatterThread, EspThreadNetwork};

    #[cfg(esp_idf_bt_bluedroid_enabled)]
    use esp_idf_svc::bt::reduce_bt_memory;
    use esp_idf_svc::eventloop::EspSystemEventLoop;
    use esp_idf_svc::hal::peripherals::Peripherals;
    use esp_idf_svc::hal::task::block_on;
    use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
    use esp_idf_svc::io::vfs::MountedEventfs;
    use esp_idf_svc::nvs::EspDefaultNvsPartition;

    use log::{error, info};

    use static_cell::StaticCell;

    extern crate alloc;

    const STACK_SIZE: usize = 10 * 1024;
    const BUMP_SIZE: usize = 14000 + BTP_BUMP_SIZE;

    pub fn main() -> Result<(), anyhow::Error> {
        esp_idf_svc::log::init_from_env();

        info!("Starting...");

        ThreadSpawnConfiguration::set(&ThreadSpawnConfiguration {
            name: Some(c"matter"),
            ..Default::default()
        })?;

        // Run in a higher-prio thread to avoid issues with `async-io` getting
        // confused by the low priority of the ESP IDF main task
        // Also allocate a very large stack (for now) as `rs-matter` futures do occupy quite some space
        let thread = std::thread::Builder::new()
            .stack_size(STACK_SIZE)
            .spawn(run)
            .unwrap();

        thread.join().unwrap()
    }

    #[inline(never)]
    #[cold]
    fn run() -> Result<(), anyhow::Error> {
        // `pin!` keeps the future in this frame: passed by value, `block_on` would copy it into its own
        let result = block_on(pin!(matter()));

        if let Err(e) = &result {
            error!("Matter aborted execution with error: {e:?}");
        }
        {
            info!("Matter finished execution successfully");
        }

        result
    }

    async fn matter() -> Result<(), anyhow::Error> {
        // Initialize the Matter stack (can be done only once),
        // as we'll run it in this thread
        let stack = MATTER_STACK.uninit().init_with(MatterStack::init(
            &TEST_DEV_DET,
            TEST_DEV_COMM,
            &TEST_DEV_ATT,
        ));

        info!("Matter initialized");

        // Take some generic ESP-IDF stuff we'll need later
        let sysloop = EspSystemEventLoop::take()?;
        let nvs = EspDefaultNvsPartition::take()?;
        // `mut` is only needed for `reduce_bt_memory`'s reborrow below, under Bluedroid.
        #[cfg_attr(not(esp_idf_bt_bluedroid_enabled), allow(unused_mut))]
        let mut peripherals = Peripherals::take()?;

        let mounted_event_fs = Arc::new(MountedEventfs::mount(6)?);
        init_async_io(mounted_event_fs.clone())?;

        #[cfg(feature = "examples-heap-monitor")]
        spawn_heap_monitor()?;

        // Frees the Classic-BT memory pool in BLE-only mode. Only available with the Bluedroid
        // host; NimBLE (and the H2/C6, which have no Classic BT) have nothing to free here.
        #[cfg(esp_idf_bt_bluedroid_enabled)]
        reduce_bt_memory(unsafe { peripherals.modem.reborrow() })?;

        // Create the default crypto provider using the STD CSPRNG provided by the `rand` crate
        let crypto = default_crypto(rand::rng(), DAC_PRIVKEY);

        let mut weak_rand = crypto.weak_rand()?;

        // Our "light" on-off handler.
        // It will toggle the light state every 5 seconds
        let on_off = OnOffHandler::new_standalone(
            Dataver::new_rand(&mut weak_rand),
            LIGHT_ENDPOINT_ID,
            VENDOR_KEYS_START,
            TestOnOffDeviceLogic::new(true),
        );

        // Chain our endpoint clusters with the
        // (root) Endpoint 0 system clusters in the final handler
        let handler = EmptyHandler
            // The Endpoint 0 system clusters that are ours to provide.
            // The stack adds the operational network clusters (Network Commissioning,
            // General Commissioning, General Diagnostics and Wifi/Thread/Ethernet
            // Diagnostics) on top, because only it knows the network driver state.
            // Chain any extra Endpoint 0 clusters of your own the same way.
            .chain(
                |e, _| e == ROOT_ENDPOINT_ID,
                Async(MatterStack::<0, EspThreadNetwork>::root_handler(
                    stack.matter(),
                    &EspSwDiag,
                    &mut weak_rand,
                )),
            )
            // Our on-off cluster, on Endpoint 1
            .chain(
                |e, c| e == LIGHT_ENDPOINT_ID && c == TestOnOffDeviceLogic::CLUSTER.id,
                Async(on_off::HandlerAdaptor(&on_off)),
            )
            // Each Endpoint needs a Descriptor cluster too
            // Just use the one that `rs-matter` provides out of the box
            .chain(
                |e, c| e == LIGHT_ENDPOINT_ID && c == DescHandler::CLUSTER.id,
                Async(desc::DescHandler::new(Dataver::new_rand(&mut weak_rand)).adapt()),
            );

        // Create a KV BLOB store and load any previously saved state of `rs-matter`
        // `EspKvBlobStore` saves to an ESP-IDF NVS namespace
        // However, for this demo and for simplicity, we use a dummy KV BLOB store that does nothing
        let mut store = DummyKvBlobStore;
        stack.startup(&crypto, &mut store).await?;

        // Wrap the KV BLOB store as a shared reference, so that it can be used both by `rs-matter` and the user
        let kv = stack.kv(store);

        // Run the Matter stack with our handler
        // Using `pin!` is completely optional, but reduces the size of the final future
        let matter = pin!(stack.run_thread(
            // The Matter stack needs the Thread/BLE modem peripheral
            EspMatterThread::new(peripherals.modem, sysloop, nvs, mounted_event_fs, stack),
            // The crypto provider
            &crypto,
            // Our `AsyncHandler` + `AsyncMetadata` impl
            (NODE, handler),
            // The Matter stack needs a blob store to store its state
            &kv,
            // No user future to run
            (),
        ));

        info!("Async Matter task runner initialized");

        info!("About to run Matter");

        // Run Matter
        matter.await?;

        Ok(())
    }

    /// Periodically report free + total internal RAM, so the steady-state headroom (once
    /// rs-matter, OpenThread and the BLE host have all claimed their share) can be observed.
    #[cfg(feature = "examples-heap-monitor")]
    fn spawn_heap_monitor() -> Result<(), anyhow::Error> {
        use esp_idf_svc::sys::{heap_caps_get_info, multi_heap_info_t, MALLOC_CAP_INTERNAL};

        ThreadSpawnConfiguration::set(&ThreadSpawnConfiguration {
            name: Some(c"heap-monitor"),
            ..Default::default()
        })?;

        std::thread::Builder::new()
            .stack_size(3092)
            .spawn(|| loop {
                let mut info: multi_heap_info_t = unsafe { core::mem::zeroed() };
                unsafe { heap_caps_get_info(&mut info, MALLOC_CAP_INTERNAL) };
                info!(
                    "HEAP internal: free={} largest={} min_ever={} allocated={} (bytes)",
                    info.total_free_bytes,
                    info.largest_free_block,
                    info.minimum_free_bytes,
                    info.total_allocated_bytes,
                );

                std::thread::sleep(core::time::Duration::from_secs(5));
            })?;

        Ok(())
    }

    /// The Matter stack is allocated statically to avoid
    /// program stack blowups.
    /// It is also a mandatory requirement when the `ThreadBle` stack variation is used.
    static MATTER_STACK: StaticCell<MatterStack<BUMP_SIZE, EspThreadNetwork>> = StaticCell::new();

    /// Endpoint 0 (the root endpoint) always runs
    /// the hidden Matter system clusters, so we pick ID=1
    const LIGHT_ENDPOINT_ID: u16 = 1;

    /// The Matter Light device Node
    const NODE: Node = Node {
        endpoints: &[
            root_endpoint!(
                thread,
                sw_diag(heap, watermarks, thread),
                thread_diag(
                    mle_counts,
                    mac_counts,
                    active_timestamp,
                    pending_timestamp,
                    delay
                )
            ),
            Endpoint::new(
                LIGHT_ENDPOINT_ID,
                devices!(DEV_TYPE_ON_OFF_LIGHT),
                clusters!(DescHandler::CLUSTER, TestOnOffDeviceLogic::CLUSTER),
            ),
        ],
    };
}
