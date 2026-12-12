import CRTOCore
import XCTest

final class FITCoreTests: XCTestCase {
    func testImportedSeriesAndSnapshotBoundaries() throws {
        let samples = [5.0, 10.0].map { seconds in
            var sample = RTOCoreSampleV1()
            sample.telemetry.abi_version = UInt32(RTO_CORE_SNAPSHOT_ABI_VERSION_V6)
            sample.telemetry.struct_size = UInt32(MemoryLayout<RTOTelemetrySnapshotV6>.size)
            sample.telemetry.valid_fields = UInt64(RTO_VALID_ELAPSED_SECONDS.rawValue)
            sample.telemetry.elapsed_seconds = seconds
            return sample
        }
        var error = RTOCoreErrorV1()
        let session = try XCTUnwrap(samples.withUnsafeBufferPointer {
            rto_series_create_v1($0.baseAddress, $0.count, nil, 0, false, &error)
        })
        defer { rto_session_release_v1(session) }
        for (time, endpoint) in [(-1.0, 5.0), (20.0, 10.0)] {
            var value = RTOCoreSampleV1()
            XCTAssertTrue(rto_series_sample_v1(session, time, &value))
            XCTAssertEqual(value.telemetry.elapsed_seconds, endpoint)
        }
        var snapshot = RTOTelemetrySnapshotV6()
        XCTAssertFalse(rto_session_sample_v6(session, .nan, &snapshot, &error))
        XCTAssertEqual(error.code, Int32(RTO_CORE_ERROR_INVALID_ARGUMENT.rawValue))
        XCTAssertTrue(rto_session_sample_v6(session, -1, &snapshot, &error))
        XCTAssertEqual(snapshot.elapsed_seconds, 0)
        XCTAssertTrue(rto_session_sample_v6(session, 20, &snapshot, &error))
        XCTAssertEqual(snapshot.abi_version, 6)
        XCTAssertEqual(snapshot.struct_size, 200)
        XCTAssertEqual(snapshot.elapsed_seconds, rto_session_duration_v1(session))
    }
}
